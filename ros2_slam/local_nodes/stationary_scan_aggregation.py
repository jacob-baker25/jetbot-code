#!/usr/bin/env python3
"""Build one temporal-median LaserScan payload per stationary stop.

This module has no ROS imports.  It operates on the JSON payloads stored by
``replay_recorder.py`` so episode selection and median construction can be
tested offline.  Odometry and TF are never modified; the replay player merely
replaces a run of stationary scans with one aggregate emitted at the final
scan's original sequence and timestamp.
"""
import copy
import math
import statistics


NANOSECONDS = 1000000000


class StationaryAggregationError(RuntimeError):
    pass


def stamp_seconds(header):
    return int(header["sec"]) + int(header["nanosec"]) / float(NANOSECONDS)


def angle_difference(first, second):
    return math.atan2(math.sin(second - first), math.cos(second - first))


def finite_number(value):
    return value is not None and math.isfinite(float(value))


class StationaryMedianScanSelector(object):
    """Select stationary episodes and construct one median scan per episode."""

    def __init__(self, timeline, maximum_scan_translation=0.003,
                 maximum_scan_rotation=math.radians(1.0),
                 maximum_episode_translation=0.03,
                 maximum_episode_rotation=math.radians(2.0),
                 maximum_gap=0.30, minimum_episode_scans=8,
                 minimum_observation_fraction=0.60):
        values = (
            maximum_scan_translation,
            maximum_scan_rotation,
            maximum_episode_translation,
            maximum_episode_rotation,
            maximum_gap,
            minimum_observation_fraction,
        )
        if any(not math.isfinite(float(value)) or float(value) <= 0
               for value in values):
            raise ValueError("Stationary aggregation thresholds must be positive")
        if int(minimum_episode_scans) != minimum_episode_scans \
                or minimum_episode_scans < 2:
            raise ValueError("Minimum episode scans must be an integer >= 2")
        if minimum_observation_fraction > 1:
            raise ValueError("Minimum observation fraction must not exceed 1")
        self.timeline = timeline
        self.maximum_scan_translation = float(maximum_scan_translation)
        self.maximum_scan_rotation = float(maximum_scan_rotation)
        self.maximum_episode_translation = float(maximum_episode_translation)
        self.maximum_episode_rotation = float(maximum_episode_rotation)
        self.maximum_gap = float(maximum_gap)
        self.minimum_episode_scans = int(minimum_episode_scans)
        self.minimum_observation_fraction = float(
            minimum_observation_fraction)
        self.selected = {}
        self.observed_scans = 0
        self.stationary_scans = 0
        self.scans_without_coverage = 0
        self.episode_candidates = 0
        self.short_episodes_rejected = 0
        self.published_episodes = 0
        self.published_episode_scan_counts = []
        self.published_sequences = []
        self.published_end_stamps = []
        self.output_valid_bins = []

    def scan_state(self, payload):
        end = stamp_seconds(payload["header"])
        duration = float(payload["scan_time"])
        if not math.isfinite(duration) or duration <= 0:
            raise StationaryAggregationError(
                "Laser scan_time must be finite and positive")
        start = end - duration
        if not self.timeline.covers(start, end):
            self.scans_without_coverage += 1
            return None
        start_pose = self.timeline.interpolate(start)
        end_pose = self.timeline.interpolate(end)
        translation = math.hypot(
            end_pose[0] - start_pose[0], end_pose[1] - start_pose[1])
        rotation = abs(angle_difference(start_pose[2], end_pose[2]))
        return {
            "end": end,
            "pose": end_pose,
            "stationary": (
                translation <= self.maximum_scan_translation
                and rotation <= self.maximum_scan_rotation),
        }

    def same_episode(self, first_state, previous_state, current_state):
        first_pose = first_state["pose"]
        pose = current_state["pose"]
        return (
            current_state["end"] - previous_state["end"] <= self.maximum_gap
            and math.hypot(
                pose[0] - first_pose[0], pose[1] - first_pose[1])
            <= self.maximum_episode_translation
            and abs(angle_difference(first_pose[2], pose[2]))
            <= self.maximum_episode_rotation
        )

    @staticmethod
    def validate_geometry(payloads):
        first = payloads[0]
        count = len(first.get("ranges", []))
        if count < 2 or len(first.get("intensities", [])) != count:
            raise StationaryAggregationError("Invalid LaserScan array lengths")
        fields = (
            "angle_min", "angle_max", "angle_increment",
            "range_min", "range_max",
        )
        for payload in payloads[1:]:
            if (len(payload.get("ranges", [])) != count
                    or len(payload.get("intensities", [])) != count):
                raise StationaryAggregationError(
                    "Stationary episode changed LaserScan array lengths")
            for field in fields:
                if not math.isclose(
                        float(payload[field]), float(first[field]),
                        rel_tol=0.0, abs_tol=1e-12):
                    raise StationaryAggregationError(
                        "Stationary episode changed LaserScan geometry")
        return count

    def aggregate(self, episode):
        payloads = [item[2] for item in episode]
        count = self.validate_geometry(payloads)
        required = int(math.ceil(
            self.minimum_observation_fraction * len(payloads)))
        ranges = []
        intensities = []
        for index in range(count):
            valid = [
                (float(payload["ranges"][index]),
                 payload["intensities"][index])
                for payload in payloads
                if finite_number(payload["ranges"][index])
            ]
            if len(valid) < required:
                ranges.append(None)
                intensities.append(0.0)
                continue
            ranges.append(statistics.median([item[0] for item in valid]))
            quality = [float(item[1]) for item in valid
                       if finite_number(item[1])]
            intensities.append(statistics.median(quality) if quality else 0.0)
        result = copy.deepcopy(payloads[-1])
        result["ranges"] = ranges
        result["intensities"] = intensities
        return result

    def finish_episode(self, episode):
        if not episode:
            return
        self.episode_candidates += 1
        if len(episode) < self.minimum_episode_scans:
            self.short_episodes_rejected += 1
            return
        sequence = int(episode[-1][0])
        if sequence in self.selected:
            raise StationaryAggregationError("Duplicate selected scan sequence")
        aggregate = self.aggregate(episode)
        self.selected[sequence] = aggregate
        self.published_episodes += 1
        self.published_episode_scan_counts.append(len(episode))
        self.published_sequences.append(sequence)
        self.published_end_stamps.append(stamp_seconds(aggregate["header"]))
        self.output_valid_bins.append(sum(
            1 for value in aggregate["ranges"] if finite_number(value)))

    def prepare(self, records):
        if self.selected or self.observed_scans:
            raise StationaryAggregationError(
                "Stationary selector may only be prepared once")
        current = []
        states = []
        previous_sequence = None
        for sequence, payload in records:
            sequence = int(sequence)
            if previous_sequence is not None and sequence <= previous_sequence:
                raise StationaryAggregationError(
                    "Scan sequences must increase")
            previous_sequence = sequence
            self.observed_scans += 1
            state = self.scan_state(payload)
            if state is None or not state["stationary"]:
                self.finish_episode(current)
                current = []
                states = []
                continue
            self.stationary_scans += 1
            if current and not self.same_episode(states[0], states[-1], state):
                self.finish_episode(current)
                current = []
                states = []
            current.append((sequence, state, payload))
            states.append(state)
        self.finish_episode(current)
        if not self.selected:
            raise StationaryAggregationError(
                "No stationary episode met the dwell requirement")
        return self

    @classmethod
    def from_connection(cls, connection, timeline, **kwargs):
        selector = cls(timeline, **kwargs)
        import json

        def records():
            for sequence, encoded in connection.execute(
                    "SELECT sequence, payload FROM messages "
                    "WHERE topic='/scan_slam' ORDER BY sequence"):
                yield sequence, json.loads(encoded)

        return selector.prepare(records())

    def payload_for(self, sequence):
        return self.selected.get(int(sequence))

    def summary(self):
        return {
            "maximum_scan_translation_m": self.maximum_scan_translation,
            "maximum_scan_rotation_deg": math.degrees(
                self.maximum_scan_rotation),
            "maximum_episode_translation_m": (
                self.maximum_episode_translation),
            "maximum_episode_rotation_deg": math.degrees(
                self.maximum_episode_rotation),
            "maximum_gap_s": self.maximum_gap,
            "minimum_episode_scans": self.minimum_episode_scans,
            "minimum_observation_fraction": (
                self.minimum_observation_fraction),
            "observed_scans": self.observed_scans,
            "stationary_scans": self.stationary_scans,
            "scans_without_coverage": self.scans_without_coverage,
            "episode_candidates": self.episode_candidates,
            "short_episodes_rejected": self.short_episodes_rejected,
            "published_episodes": self.published_episodes,
            "published_episode_scan_counts": (
                self.published_episode_scan_counts),
            "published_sequences": self.published_sequences,
            "published_end_stamps": self.published_end_stamps,
            "output_valid_bins": self.output_valid_bins,
        }


class CheckpointMedianScanSelector(StationaryMedianScanSelector):
    """Build one stationary median in a fixed window before each checkpoint."""

    def __init__(self, timeline, checkpoints, dwell_window=2.5, **kwargs):
        super(CheckpointMedianScanSelector, self).__init__(timeline, **kwargs)
        if not math.isfinite(float(dwell_window)) or dwell_window <= 0:
            raise ValueError("Checkpoint dwell window must be positive")
        if not checkpoints:
            raise ValueError("At least one checkpoint is required")
        self.checkpoints = [
            (str(item[0]), float(item[1])) for item in checkpoints]
        if any(current[1] <= previous[1]
               for previous, current in zip(
                   self.checkpoints, self.checkpoints[1:])):
            raise ValueError("Checkpoint times must increase")
        self.dwell_window = float(dwell_window)
        self.checkpoint_selections = []

    def prepare(self, records):
        if self.selected or self.observed_scans:
            raise StationaryAggregationError(
                "Stationary selector may only be prepared once")
        candidates = []
        previous_sequence = None
        for sequence, payload in records:
            sequence = int(sequence)
            if previous_sequence is not None and sequence <= previous_sequence:
                raise StationaryAggregationError(
                    "Scan sequences must increase")
            previous_sequence = sequence
            self.observed_scans += 1
            state = self.scan_state(payload)
            if state is not None and state["stationary"]:
                self.stationary_scans += 1
                candidates.append((sequence, state, payload))

        for label, checkpoint_time in self.checkpoints:
            episode = [
                item for item in candidates
                if checkpoint_time - self.dwell_window
                <= item[1]["end"] <= checkpoint_time]
            if episode:
                contiguous = [episode[0]]
                for item in episode[1:]:
                    if not self.same_episode(
                            contiguous[0][1], contiguous[-1][1], item[1]):
                        break
                    contiguous.append(item)
                episode = contiguous
            before = self.published_episodes
            self.finish_episode(episode)
            if self.published_episodes == before:
                raise StationaryAggregationError(
                    "Checkpoint {} has no qualifying stationary dwell".format(
                        label))
            self.checkpoint_selections.append({
                "label": label,
                "checkpoint_time_unix": checkpoint_time,
                "scan_count": len(episode),
                "published_sequence": self.published_sequences[-1],
                "published_end_stamp": self.published_end_stamps[-1],
                "checkpoint_minus_scan_end_s": (
                    checkpoint_time - self.published_end_stamps[-1]),
            })
        return self

    @classmethod
    def from_connection(cls, connection, timeline, checkpoints, **kwargs):
        selector = cls(timeline, checkpoints, **kwargs)
        import json

        def records():
            for sequence, encoded in connection.execute(
                    "SELECT sequence, payload FROM messages "
                    "WHERE topic='/scan_slam' ORDER BY sequence"):
                yield sequence, json.loads(encoded)

        return selector.prepare(records())

    def summary(self):
        result = super(CheckpointMedianScanSelector, self).summary()
        result["selection_policy"] = "checkpoint_aligned_preceding_dwell"
        result["dwell_window_s"] = self.dwell_window
        result["checkpoint_selections"] = self.checkpoint_selections
        return result
