"""Run: python3 -m unittest discover -s ros2_slam/analysis -p 'test_*.py' -v

The C++ test compiles the production configure(), helper, and Karto accessors
against a minimal Node test double. It is not a ROS/Jetson integration build.
"""
import ast
import contextlib
import io
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import types
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "local_nodes"))
from matcher_profiles import (
    BASELINE, PROFILE_FILES, check_karto_config, expected_parameters,
    resolve_profile_file)
from analyze_experiments import analyze_directory, markdown_report


def log_for(profile):
    return "\n".join("KARTO_CONFIG {}={:.12g}".format(k, v)
                     for k, v in expected_parameters(profile).items())


def scalar_yaml(path):
    # These checked-in files only have scalar values; no external dependency.
    out = {}
    for line in path.read_text().splitlines():
        match = re.match(r"\s+(\w+):\s+([^#]+)", line)
        if match:
            raw = match.group(2).strip()
            out[match.group(1)] = {"true": 1.0, "false": 0.0}.get(raw, raw)
    return out


class ProfilesTest(unittest.TestCase):
    def test_profile_resolution_prefers_overlay_then_pinned_source(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            package = root / "package"
            source = root / "source"
            filename = PROFILE_FILES["guarded_strict_range4"]
            source_file = source / "slam_toolbox/config" / filename
            source_file.parent.mkdir(parents=True)
            source_file.write_text("source")
            self.assertEqual(
                resolve_profile_file(
                    "guarded_strict_range4", str(package), str(source)),
                str(source_file))
            package_file = package / "config" / filename
            package_file.parent.mkdir(parents=True)
            package_file.write_text("installed")
            self.assertEqual(
                resolve_profile_file(
                    "guarded_strict_range4", str(package), str(source)),
                str(package_file))

    def test_missing_profile_fails_closed(self):
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(FileNotFoundError):
                resolve_profile_file(
                    "guarded_strict_range4",
                    str(Path(folder) / "package"),
                    str(Path(folder) / "source"))

    def test_stable025_candidate_changes_only_distance_threshold(self):
        config_root = ROOT / "slam_toolbox/config"
        strict = scalar_yaml(
            config_root / "mapper_params_online_sync_guarded_strict.yaml")
        stable = scalar_yaml(
            config_root /
            "mapper_params_online_sync_guarded_strict_stable025.yaml")
        self.assertEqual(set(strict), set(stable))
        differences = {key for key in strict if strict[key] != stable[key]}
        self.assertEqual(differences, {"minimum_travel_distance"})
        self.assertEqual(float(strict["minimum_travel_distance"]), 0.5)
        self.assertEqual(float(stable["minimum_travel_distance"]), 0.25)

    def test_heading025_candidate_changes_only_heading_threshold(self):
        config_root = ROOT / "slam_toolbox/config"
        strict = scalar_yaml(
            config_root / "mapper_params_online_sync_guarded_strict.yaml")
        heading025 = scalar_yaml(
            config_root /
            "mapper_params_online_sync_guarded_strict_heading025.yaml")
        self.assertEqual(set(strict), set(heading025))
        differences = {key for key in strict if strict[key] != heading025[key]}
        self.assertEqual(differences, {"minimum_travel_heading"})
        self.assertEqual(float(strict["minimum_travel_heading"]), 0.5)
        self.assertEqual(float(heading025["minimum_travel_heading"]), 0.25)

    def test_range6_candidate_changes_only_maximum_laser_range(self):
        config_root = ROOT / "slam_toolbox/config"
        strict = scalar_yaml(
            config_root / "mapper_params_online_sync_guarded_strict.yaml")
        range6 = scalar_yaml(
            config_root / "mapper_params_online_sync_guarded_strict_range6.yaml")
        self.assertEqual(set(strict), set(range6))
        differences = {key for key in strict if strict[key] != range6[key]}
        self.assertEqual(differences, {"max_laser_range"})
        self.assertEqual(float(strict["max_laser_range"]), 12.0)
        self.assertEqual(float(range6["max_laser_range"]), 6.0)

    def test_evidence_selected_range_candidates_change_only_range(self):
        config_root = ROOT / "slam_toolbox/config"
        strict = scalar_yaml(
            config_root / "mapper_params_online_sync_guarded_strict.yaml")
        for filename, expected in (
                ("mapper_params_online_sync_guarded_strict_range35.yaml", 3.5),
                ("mapper_params_online_sync_guarded_strict_range4.yaml", 4.0)):
            candidate = scalar_yaml(config_root / filename)
            self.assertEqual(set(strict), set(candidate), filename)
            differences = {
                key for key in strict if strict[key] != candidate[key]}
            self.assertEqual(
                differences, {"max_laser_range"}, filename)
            self.assertEqual(
                float(candidate["max_laser_range"]), expected, filename)

    def test_range4_translation_diagnostics_change_only_guard(self):
        config_root = ROOT / "slam_toolbox/config"
        range4 = scalar_yaml(
            config_root /
            "mapper_params_online_sync_guarded_strict_range4.yaml")
        for filename, expected in (
                ("mapper_params_online_sync_guarded_strict_range4_translation012.yaml",
                 0.12),
                ("mapper_params_online_sync_guarded_strict_range4_translation020_diagnostic.yaml",
                 0.20)):
            candidate = scalar_yaml(config_root / filename)
            self.assertEqual(set(range4), set(candidate), filename)
            differences = {
                key for key in range4 if range4[key] != candidate[key]}
            self.assertEqual(
                differences, {"sequential_match_maximum_translation"},
                filename)
            self.assertEqual(
                float(candidate["max_laser_range"]), 4.0, filename)
            self.assertEqual(
                float(candidate["sequential_match_maximum_translation"]),
                expected, filename)

    def test_range4_distance025_changes_only_keyframe_distance(self):
        config_root = ROOT / "slam_toolbox/config"
        range4 = scalar_yaml(
            config_root /
            "mapper_params_online_sync_guarded_strict_range4.yaml")
        candidate = scalar_yaml(
            config_root /
            "mapper_params_online_sync_guarded_strict_range4_distance025.yaml")
        self.assertEqual(set(range4), set(candidate))
        differences = {
            key for key in range4 if range4[key] != candidate[key]}
        self.assertEqual(differences, {"minimum_travel_distance"})
        self.assertEqual(float(candidate["minimum_travel_distance"]), 0.25)
        self.assertEqual(float(candidate["minimum_travel_heading"]), 0.5)
        self.assertEqual(float(candidate["max_laser_range"]), 4.0)
        self.assertEqual(
            float(candidate["sequential_match_maximum_translation"]), 0.05)

    def test_profiles_match_effective_defaults_and_only_width_differs(self):
        profiles = {}
        for name, filename in PROFILE_FILES.items():
            values = scalar_yaml(ROOT / "slam_toolbox/config" / filename)
            for key, expected in expected_parameters(name).items():
                self.assertEqual(float(values[key]), expected, key)
            profiles[name] = values
        differing = {key for key in profiles["baseline"]
                     if profiles["baseline"][key] != profiles["narrow"][key]}
        self.assertEqual(differing, {"correlation_search_space_dimension"})
        guarded_differences = {key for key in profiles["baseline"]
                               if profiles["baseline"][key] != profiles["guarded"][key]}
        self.assertEqual(guarded_differences, {
            "correlation_search_space_dimension",
            "sequential_match_minimum_response",
            "sequential_match_maximum_translation",
            "sequential_match_maximum_rotation",
        })
        strict_differences = {key for key in profiles["guarded"]
                              if profiles["guarded"][key] !=
                              profiles["guarded_strict"][key]}
        self.assertEqual(strict_differences, {"sequential_match_maximum_translation"})
        range4_differences = {
            key for key in profiles["guarded_strict"]
            if profiles["guarded_strict"][key] !=
            profiles["guarded_strict_range4"][key]}
        self.assertEqual(range4_differences, {"max_laser_range"})

    def test_valid_internal_values_pass(self):
        for profile in PROFILE_FILES:
            actual, errors = check_karto_config(log_for(profile), profile)
            self.assertEqual(errors, [])
            self.assertEqual(len(actual), 31)

    def test_old_binary_or_wrong_profile_fails(self):
        self.assertTrue(check_karto_config("", "baseline")[1])
        self.assertTrue(check_karto_config(log_for("baseline"), "narrow")[1])
        text = log_for("narrow").replace(
            "distance_variance_penalty=0.5", "distance_variance_penalty=0.09")
        self.assertTrue(check_karto_config(text, "narrow")[1])

    def test_nonfinite_conflicting_missing_and_malformed_fail(self):
        for value in ("nan", "inf", "garbage"):
            text = log_for("narrow").replace(
                "minimum_distance_penalty=0.05", "minimum_distance_penalty=" + value)
            self.assertTrue(check_karto_config(text, "narrow")[1])
        self.assertTrue(check_karto_config(log_for("narrow") +
                        "\nKARTO_CONFIG minimum_distance_penalty=0.5", "narrow")[1])
        self.assertTrue(check_karto_config(log_for("narrow").replace(
                        "KARTO_CONFIG minimum_distance_penalty=0.05", ""), "narrow")[1])

    def test_session_guard_uses_internal_log_and_saves_failure(self):
        # Compile only the real guard method, without importing JetBot or ROS.
        tree = ast.parse((ROOT / "local_nodes/mapping_session.py").read_text())
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef)
                   and n.name == "MappingSession")
        method = next(n for n in cls.body if isinstance(n, ast.FunctionDef)
                      and n.name == "verify_karto_config")
        module = ast.parse("")
        module.body = [method]
        for text, expected in [(log_for("narrow"), True),
                               (log_for("baseline"), False), ("", False)]:
            ticks = iter([0.0, 0.0, 6.0])
            namespace = {
                "check_karto_config": check_karto_config,
                "expected_parameters": expected_parameters,
                "time": types.SimpleNamespace(monotonic=lambda: next(ticks)),
                "rclpy": types.SimpleNamespace(spin_once=lambda *a, **k: None),
            }
            exec(compile(ast.fix_missing_locations(module), "session_guard", "exec"), namespace)
            with tempfile.TemporaryDirectory() as folder:
                log = Path(folder) / "slam.log"
                log.write_text(text)
                session = types.SimpleNamespace(matcher_profile="narrow",
                    process_log_paths={"slam": str(log)}, preflight_results={})
                with contextlib.redirect_stdout(io.StringIO()):
                    result = namespace["verify_karto_config"](session)
                self.assertEqual(result, expected)
                self.assertEqual(session.preflight_results["karto_config"]["passed"], expected)

    def test_analyzer_rejects_failed_guard_and_separates_profiles(self):
        rows = []
        for profile in PROFILE_FILES:
            for passed in (True, False):
                with tempfile.TemporaryDirectory() as folder:
                    pose = {"x": 0, "y": 0, "yaw_deg": 0}
                    results = {"configuration": {"matcher_profile": profile,
                               "scan_distance_gate_mode": "euclidean_heading"},
                               "runtime_gate_mode": "euclidean_heading",
                               "run_status": "complete",
                               "preflight": {"karto_config": {"passed": passed}},
                               "checkpoints": [{"label": label, "rf2o": pose, "slam": pose}
                                               for label in ("start", "final")]}
                    (Path(folder) / "results.json").write_text(json.dumps(results))
                    row = analyze_directory(folder)
                    self.assertEqual(row["validity"], "valid_complete" if passed
                                     else "exclude_karto_config")
                    rows.append(row)
        report = markdown_report(rows, "test")
        self.assertIn("| euclidean_heading | baseline | rf2o | 1 |", report)
        self.assertIn("| euclidean_heading | guarded | rf2o | 1 |", report)
        self.assertIn("| euclidean_heading | guarded_strict | rf2o | 1 |", report)
        self.assertIn(
            "| euclidean_heading | guarded_strict_range4 | rf2o | 1 |",
            report)
        self.assertIn("| euclidean_heading | narrow | rf2o | 1 |", report)

    def test_analyzer_separates_odometry_modes(self):
        rows = []
        for odom_mode in ("rf2o", "imu_yaw"):
            with tempfile.TemporaryDirectory() as folder:
                pose = {"x": 0, "y": 0, "yaw_deg": 0}
                results = {
                    "configuration": {
                        "matcher_profile": "narrow",
                        "scan_distance_gate_mode": "euclidean_heading",
                        "odom_mode": odom_mode,
                    },
                    "runtime_gate_mode": "euclidean_heading",
                    "run_status": "complete",
                    "preflight": {
                        "karto_config": {"passed": True},
                        "odom_source": {"passed": True},
                    },
                    "checkpoints": [
                        {"label": label, "rf2o": pose, "slam": pose}
                        for label in ("start", "final")
                    ],
                }
                (Path(folder) / "results.json").write_text(json.dumps(results))
                rows.append(analyze_directory(folder))
        report = markdown_report(rows, "test")
        self.assertIn("| euclidean_heading | narrow | imu_yaw | 1 |", report)
        self.assertIn("| euclidean_heading | narrow | rf2o | 1 |", report)

    def test_python36_syntax(self):
        # Newer Python can validate against the Jetson's Python 3.6 grammar.
        if sys.version_info >= (3, 8):
            for filename in ("mapping_session.py", "matcher_profiles.py"):
                ast.parse((ROOT / "local_nodes" / filename).read_text(), feature_version=(3, 6))
            ast.parse((ROOT / "slam_toolbox/launch/online_sync_launch.py").read_text(),
                      feature_version=(3, 6))
            ast.parse((ROOT / "run_hallway_trial.py").read_text(), feature_version=(3, 6))

    @unittest.skipUnless(shutil.which("bash"), "bash required for deployment test")
    def test_deploy_copies_repair_profiles_helper_and_preserves_backup(self):
        script = (ROOT / "deploy_scan_gate_diagnostics.sh").read_text()
        block = script.split("FILES=(", 1)[1].split(")", 1)[0]
        files = re.findall(r'"([^"]+)"', block)
        self.assertIn("slam_toolbox/src/slam_mapper.cpp", files)
        self.assertIn("local_nodes/matcher_profiles.py", files)
        self.assertIn("slam_toolbox/config/mapper_params_online_sync_narrow.yaml", files)
        with tempfile.TemporaryDirectory() as folder:
            staging = Path(folder) / "repo"
            workspace = Path(folder) / "workspace"
            (workspace / "src/slam_toolbox").mkdir(parents=True)
            (workspace / "local_nodes").mkdir()
            old_mapper = workspace / "src/slam_toolbox/src/slam_mapper.cpp"
            old_mapper.parent.mkdir()
            old_mapper.write_text("previous mapper source")
            for filename in files:
                destination = staging / filename
                destination.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(str(ROOT / filename), str(destination))
            deployed_script = staging / "deploy_scan_gate_diagnostics.sh"
            # Bash fixtures need Unix line endings and paths on Windows too.
            with deployed_script.open("w", newline="\n") as stream:
                stream.write(script)
            env = dict(os.environ, AUTOCHAIR_WS=workspace.as_posix())
            bash = "C:/Program Files/Git/bin/bash.exe" if os.name == "nt" else shutil.which("bash")
            subprocess.run([bash, deployed_script.as_posix()], env=env, check=True,
                           stdout=subprocess.PIPE)
            for filename in files:
                target = workspace / filename if filename.startswith("local_nodes/") else workspace / "src" / filename
                self.assertEqual(target.read_bytes(), (ROOT / filename).read_bytes())
            backups = list((workspace / "backups").glob("*/slam_toolbox/src/slam_mapper.cpp"))
            self.assertEqual(len(backups), 1)
            self.assertEqual(backups[0].read_text(), "previous mapper source")


@unittest.skipUnless(shutil.which("g++"), "g++ required for C++ loading regression")
class CppLoadingTest(unittest.TestCase):
    def test_real_configure_and_accessors_with_ros_parameter_semantics(self):
        source = (ROOT / "slam_toolbox/src/slam_mapper.cpp").read_text()
        helper = source[source.index("template<typename T>"):
                        source.index("}  // namespace")]
        configure = source[source.index("void SMapper::configure"):
                           source.index("void SMapper::Reset")]
        # Strip the trailing separator comment, preserving the complete function.
        configure = configure[:configure.rfind("/*****")]
        implementation = (ROOT / "slam_toolbox/lib/karto_sdk/src/Mapper.cpp").read_text()
        accessors = re.findall(
            r"(?:bool|int|double|void) Mapper::(?:get|set)Param\w+\([^)]*\)\s*\{[^}]*\}",
            implementation)
        accessor_text = "\n".join(accessors)
        members = sorted(set(re.findall(r"m_p\w+(?=->)", accessor_text)))
        inline_accessors = accessor_text.replace("Mapper::", "")
        code = r'''
#include <map>
#include <string>
#include <memory>
#include <stdexcept>
#include <cmath>
#include <cstdio>
#include <cassert>
using kt_double = double;
using kt_int32u = unsigned int;
using kt_int32s = int;
using kt_bool = bool;
namespace rclcpp {
struct Node {
  using SharedPtr = std::shared_ptr<Node>;
  std::map<std::string, double> declared, overrides;
  bool has_parameter(const std::string &n) { return declared.count(n); }
  template<class T> T declare_parameter(const std::string &n, const T &d) {
    if (has_parameter(n)) throw std::runtime_error("duplicate declaration");
    declared[n] = overrides.count(n) ? overrides[n] : double(d);
    return T(declared[n]);
  }
  template<class T> bool get_parameter(const std::string &n, T &v) {
    if (!has_parameter(n)) return false;
    v = T(declared[n]); return true;
  }
  int get_logger() { return 0; }
};
}
#define RCLCPP_INFO(logger, fmt, ...) std::printf(fmt "\n", __VA_ARGS__)
namespace karto {
namespace math {
template<class T> T Square(T x) { return x*x; }
double RadiansToDegrees(double x) { return x*180.0/3.141592653589793; }
double DegreesToRadians(double x) { return x*3.141592653589793/180.0; }
}
struct Cell {
  double value = 0;
  double GetValue() { return value; }
  void SetValue(double x) { value = x; }
};
struct Mapper {
'''
        code += "\n".join("std::unique_ptr<Cell> " + m + "{new Cell};" for m in members)
        code += "\n" + inline_accessors + "\n};\n}\n"
        code += helper
        code += '''
struct SMapper {
  std::unique_ptr<karto::Mapper> mapper_{new karto::Mapper};
  void configure(const rclcpp::Node::SharedPtr &node);
};
'''
        code += configure
        code += '''
int main(int argc, char **argv) {
  auto node = std::make_shared<rclcpp::Node>();
  std::string mode = argc > 1 ? argv[1] : "baseline";
  if (mode == "narrow" || mode == "guarded" || mode == "guarded_strict" ||
      mode == "guarded_strict_range4") {
    node->overrides["correlation_search_space_dimension"] = 0.3;
  }
  if (mode == "guarded" || mode == "guarded_strict" ||
      mode == "guarded_strict_range4") {
    node->overrides["sequential_match_minimum_response"] = 0.30;
    node->overrides["sequential_match_maximum_translation"] =
      (mode == "guarded_strict" || mode == "guarded_strict_range4") ?
      0.05 : 0.12;
    node->overrides["sequential_match_maximum_rotation"] = 0.13962634015954636;
  }
  if (mode == "edge") {
    node->declared["correlation_search_space_dimension"] = 0.3;
    node->overrides["distance_variance_penalty"] = 0.09;
    node->overrides["use_scan_matching"] = 0;
    node->overrides["do_loop_closing"] = 0;
    node->overrides["link_match_minimum_response_fine"] = 0;
  }
  SMapper mapper;
  mapper.configure(node);
  if (mode == "edge") {
    assert(mapper.mapper_->getParamCorrelationSearchSpaceDimension() == 0.3);
    assert(std::abs(mapper.mapper_->getParamDistanceVariancePenalty() - 0.09) < 1e-10);
    assert(!mapper.mapper_->getParamUseScanMatching());
    assert(!mapper.mapper_->getParamDoLoopClosing());
    assert(mapper.mapper_->getParamLinkMatchMinimumResponseFine() == 0);
  }
}
'''
        with tempfile.TemporaryDirectory() as folder:
            src = Path(folder) / "test.cpp"
            exe = Path(folder) / "test"
            src.write_text(code)
            subprocess.run(["g++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                            str(src), "-o", str(exe)], check=True)
            for profile in PROFILE_FILES:
                output = subprocess.check_output([str(exe), profile]).decode()
                self.assertEqual(check_karto_config(output, profile)[1], [])
            subprocess.run([str(exe), "edge"], check=True, stdout=subprocess.PIPE)

    def test_sequential_match_guard_boundaries_and_recorded_separation(self):
        include = ROOT / "slam_toolbox/lib/karto_sdk/include"
        code = r'''
#include <cassert>
#include <cmath>
#include <limits>
#include "karto_sdk/SequentialMatchGuard.h"
using namespace karto;
int main() {
  const SequentialMatchGuardConfig off = {0.0, 0.0, 0.0};
  assert(EvaluateSequentialMatch(off, 0.0, 0, 0, 0, 99, 99, 3).accepted);
  const SequentialMatchGuardConfig guard = {0.30, 0.12, 0.13962634015954636};
  assert(EvaluateSequentialMatch(guard, 0.30, 0, 0, 0, 0.12, 0, 0.13962634015954636).accepted);
  assert(!EvaluateSequentialMatch(guard, 0.2999, 0, 0, 0, 0, 0, 0).accepted);
  assert(!EvaluateSequentialMatch(guard, 0.5, 0, 0, 0, 0.1201, 0, 0).accepted);
  assert(!EvaluateSequentialMatch(guard, 0.5, 0, 0, 0, 0, 0, 0.1397).accepted);
  assert(!EvaluateSequentialMatch(guard, std::numeric_limits<double>::quiet_NaN(),
    0, 0, 0, 0, 0, 0).accepted);
  const double pi = 3.141592653589793;
  const auto wrapped = EvaluateSequentialMatch(guard, 0.5, 0, 0, pi - 0.02,
    0, 0, -pi + 0.02);
  assert(wrapped.accepted && std::abs(wrapped.rotation_correction - 0.04) < 1e-12);

  const double healthy[][3] = {
    {0.456140, 0.0300, 2.80}, {0.485598, 0.0000, 1.20},
    {0.559923, 0.0510, 3.20}, {0.622527, 0.0100, 0.40},
    {0.564782, 0.0224, 3.00}, {0.520263, 0.0100, 0.20},
    {0.609397, 0.0283, 5.60}, {0.565398, 0.0100, 0.20},
    {0.425350, 0.0721, 3.00}, {0.438940, 0.0141, 2.40},
    {0.531652, 0.0922, 6.00}, {0.601110, 0.0224, 5.00},
    {0.590744, 0.0447, 2.80}, {0.488389, 0.0141, 2.00},
    {0.522967, 0.0000, 0.40}, {0.570014, 0.0000, 0.40},
    {0.478183, 0.0000, 0.20}, {0.512941, 0.0000, 0.40},
    {0.489617, 0.0224, 0.60}};
  for (const auto & row : healthy) {
    assert(EvaluateSequentialMatch(guard, row[0], 0, 0, 0, row[1], 0,
      row[2] * pi / 180.0).accepted);
  }
  const double hallway[][3] = {
    {0.129891, 0.1789, 20.80}, {0.120980, 0.2126, 14.20},
    {0.147915, 0.1649, 1.20}, {0.207444, 0.1393, 2.00},
    {0.172860, 0.1789, 14.40}, {0.153762, 0.0781, 3.40},
    {0.162348, 0.1565, 4.00}, {0.216111, 0.0949, 0.00},
    {0.180624, 0.0361, 0.20}, {0.212604, 0.1414, 1.80}};
  for (const auto & row : hallway) {
    const auto decision = EvaluateSequentialMatch(guard, row[0], 0, 0, 0,
      row[1], 0, row[2] * pi / 180.0);
    assert(!decision.accepted);
    assert(decision.reason == SequentialMatchDecisionReason::LowResponse);
  }

  const SequentialMatchGuardConfig strict = {0.30, 0.05, 0.13962634015954636};
  // The largest corrections observed in the successful guarded turn pair remain admitted.
  assert(EvaluateSequentialMatch(strict, 0.518, 0, 0, 0,
    0.036055, 0, 0.07678).accepted);
  assert(EvaluateSequentialMatch(strict, 0.596, 0, 0, 0,
    0.035, 0, 0.07).accepted);
  // The two suspicious accepted mixed-route corrections cross only the new limit.
  const double mixedProblematic[] = {0.0806226, 0.0824621};
  for (const double correction : mixedProblematic) {
    assert(EvaluateSequentialMatch(guard, 0.50, 0, 0, 0,
      correction, 0, 0.02).accepted);
    const auto decision = EvaluateSequentialMatch(strict, 0.50, 0, 0, 0,
      correction, 0, 0.02);
    assert(!decision.accepted);
    assert(decision.reason == SequentialMatchDecisionReason::TranslationLimit);
  }
}
'''
        with tempfile.TemporaryDirectory() as folder:
            src = Path(folder) / "guard.cpp"
            exe = Path(folder) / "guard"
            src.write_text(code)
            subprocess.run(["g++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                            "-I", str(include), str(src), "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
