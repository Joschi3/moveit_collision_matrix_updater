#!/usr/bin/env python3
"""
Check if the MoveIt SRDF collision matrix is up to date.

Supports:
  --package-urdf   (ROS 2 package containing the URDF or Xacro)
  --urdf-path      (relative path inside that package)
  --package-srdf   (ROS 2 package containing the SRDF)
  --srdf-path      (relative path inside that package)
  --xacro-arg      (optional args to pass to xacro)
  --fix            (apply changes to the original SRDF by editing only the
                    <disable_collisions> lines)
  -y / --yes       (skip confirmation prompt when using --fix)

This allows the URDF/Xacro to live in one package,
and the SRDF (moveit config) to live in another.

Procedure:
 1. Resolve URDF and SRDF package paths via ament_index_python.
 2. Generate temporary URDF if input is .xacro.
 3. Run the C++ collision updater N times (default 3), optionally in parallel:
      moveit_collision_matrix_updater <urdf> <srdf_in> <num_samples> 0.95 <srdf_out>
 4. Compute the intersection of all runs' <disable_collisions> pairs. A pair
    is kept only if it appears in every run; the emitted reason is the most
    common reason across runs (ties broken lexicographically). This
    eliminates borderline pairs that appear inconsistently due to stochastic
    sampling, while ignoring noise in the reason field.
 5. Compare the consensus pairs with the original SRDF pairs.
 6. If --fix is used, apply changes to the original SRDF by:
      - replacing the <disable_collisions> block with the consensus entries,
        sorted alphabetically by (link1, link2).
"""

import argparse
import re
import subprocess
import sys
import tempfile
import shutil
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory


# ---------------------------------------------------------------------------
# Argument parsing
# ---------------------------------------------------------------------------


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Check if MoveIt SRDF collision matrix is up to date."
    )
    parser.add_argument(
        "--package-urdf",
        required=True,
        help="ROS 2 package name containing the URDF/Xacro.",
    )
    parser.add_argument(
        "--urdf-path",
        required=True,
        help="Path to URDF or Xacro relative to package share directory.",
    )
    parser.add_argument(
        "--package-srdf",
        required=True,
        help="ROS 2 package name containing the SRDF file.",
    )
    parser.add_argument(
        "--srdf-path",
        required=True,
        help="Path to SRDF file relative to the package share directory.",
    )
    parser.add_argument(
        "--xacro-arg",
        action="append",
        default=[],
        help="Additional xacro arguments, e.g. '--xacro-arg robot_variant:=athena'. "
        "Can be specified multiple times.",
    )
    parser.add_argument(
        "--fix",
        action="store_true",
        help=(
            "If differences are found, update the original SRDF by replacing the "
            "block of <disable_collisions> entries with the consensus, sorted set."
        ),
    )
    parser.add_argument(
        "-y",
        "--yes",
        action="store_true",
        help="When used with --fix, apply changes without asking for confirmation.",
    )
    parser.add_argument(
        "--num-runs",
        type=int,
        default=3,
        help=(
            "Number of times to run the collision updater. The intersection "
            "of all runs is used as the canonical set, eliminating borderline "
            "pairs that appear inconsistently. (default: 3)"
        ),
    )
    parser.add_argument(
        "--num-samples",
        type=int,
        default=500000,
        help="Number of random samples per collision updater run. (default: 500000)",
    )
    parser.add_argument(
        "--jobs",
        type=int,
        default=1,
        help=(
            "Number of collision updater runs to execute in parallel. "
            "(default: 1, i.e. sequential)"
        ),
    )
    parser.add_argument(
        "--named-poses",
        default=None,
        help=(
            "Also scan SRDF <group_state> poses for collisions. Pass 'all' or a "
            "comma-separated list of pose names (e.g. 'folded,front'). Pairs "
            "colliding in any listed pose are added to <disable_collisions> with "
            "reason='NamedPose'. Default: skip this check."
        ),
    )
    return parser


def parse_args(argv=None):
    parser = build_arg_parser()
    return parser.parse_args(argv)


# ---------------------------------------------------------------------------
# Utilities
# ---------------------------------------------------------------------------


def run_cmd(cmd, check=True):
    result = subprocess.run(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    if check and result.returncode != 0:
        raise RuntimeError(
            f"Command failed: {' '.join(cmd)}\n"
            f"Return code: {result.returncode}\n"
            f"STDOUT:\n{result.stdout}\n"
            f"STDERR:\n{result.stderr}"
        )
    return result.stdout, result.stderr


def generate_urdf_from_xacro(xacro_path: Path, xacro_args, out_path: Path):
    cmd = ["xacro", str(xacro_path), *xacro_args, "-o", str(out_path)]
    run_cmd(cmd)


def run_collision_updater(
    urdf_path: Path,
    srdf_in: Path,
    srdf_out: Path,
    num_samples: int,
    named_poses: str | None = None,
) -> tuple[str, str]:
    executable = (
        Path(get_package_prefix("moveit_collision_matrix_updater"))
        / "lib"
        / "moveit_collision_matrix_updater"
        / "moveit_collision_matrix_updater"
    )
    cmd = [
        str(executable),
        str(urdf_path),
        str(srdf_in),
        str(num_samples),
        "0.95",
        str(srdf_out),
    ]
    if named_poses:
        cmd.append(f"--check-named-poses={named_poses}")
    return run_cmd(cmd)


_ANSI_RE = re.compile(r"\x1b\[[0-9;]*m")


def parse_named_pose_hits(stderr: str) -> dict[tuple[str, str], list[str]]:
    """Parse NAMED_POSE_HIT marker lines emitted by the C++ binary.

    Returns a dict mapping (link1, link2) -> sorted list of pose names where
    the pair was observed in collision.
    """
    hits: dict[tuple[str, str], set[str]] = {}
    for raw in stderr.splitlines():
        line = _ANSI_RE.sub("", raw)
        idx = line.find("NAMED_POSE_HIT")
        if idx < 0:
            continue
        parts = line[idx:].split()
        if len(parts) < 4:
            continue
        _, pose, link1, link2 = parts[0], parts[1], parts[2], parts[3]
        a, b = sorted([link1, link2])
        hits.setdefault((a, b), set()).add(pose)
    return {pair: sorted(poses) for pair, poses in hits.items()}


def parse_disable_collisions(srdf_path: Path) -> dict:
    """Return dict mapping (link1, link2) -> reason, where link1/link2 are sorted.

    The pair (link1, link2) is the identity; reason is metadata that may vary
    across stochastic runs of the updater.
    """
    tree = ET.parse(srdf_path)
    root = tree.getroot()
    entries: dict = {}

    for elem in root.iter():
        if elem.tag.endswith("disable_collisions"):
            link1 = elem.attrib.get("link1")
            link2 = elem.attrib.get("link2")
            reason = elem.attrib.get("reason", "")

            if link1 and link2:
                a, b = sorted([link1, link2])
                entries[(a, b)] = reason

    return entries


def compute_consensus(runs: list[dict]) -> dict:
    """Return the consensus mapping of pair -> reason across all runs.

    A pair is included only if it appears in every run (set intersection on
    pairs). The chosen reason is the most common reason seen across the runs
    that contained the pair; ties are broken by lexicographic order.
    """
    pair_sets = [set(run.keys()) for run in runs]
    common_pairs = set.intersection(*pair_sets)

    consensus: dict = {}
    for pair in common_pairs:
        reasons = [run[pair] for run in runs]
        counts = Counter(reasons)
        top_count = max(counts.values())
        candidates = sorted(r for r, c in counts.items() if c == top_count)
        consensus[pair] = candidates[0]
    return consensus


def confirm(prompt: str, assume_yes: bool) -> bool:
    """Ask user for confirmation unless assume_yes is True."""
    if assume_yes:
        print(f"{prompt} [y/N] (auto-yes due to --yes)")
        return True

    try:
        answer = input(f"{prompt} [y/N]: ").strip().lower()
    except EOFError:
        # Non-interactive environment, treat as "no"
        return False

    return answer in ("y", "yes")


def extract_disable_collision_block(lines):
    """
    Extract the contiguous block of <disable_collisions .../> lines.

    Returns:
      start_idx (int or None): index of first collision line
      end_idx   (int or None): index of last collision line (inclusive)
      entries   (list[str]):   the lines in that block

    Assumes all <disable_collisions> lines appear in a single block.
    """
    start = None
    end = None
    entries = []

    for idx, line in enumerate(lines):
        if "<disable_collisions" in line:
            if start is None:
                start = idx
            end = idx
            entries.append(line)

    return start, end, entries


def format_collision_line(a: str, b: str, reason: str) -> str:
    """Generate a canonical disable_collisions line with required escaping."""

    def escape(link):
        # MoveIt SRDF uses escaped octomap identifier:
        if link == "<octomap>":
            return "&lt;octomap&gt;"
        return link

    return (
        f'    <disable_collisions link1="{escape(a)}" '
        f'link2="{escape(b)}" reason="{reason}"/>'
    )


def apply_collision_matrix_changes(
    srdf_original: Path,
    updated_entries: dict,
):
    """
    Apply collision matrix changes to the original SRDF file in a minimal way.

    We take the provided mapping of (link1, link2) -> reason, sort by pair,
    and replace only the block of <disable_collisions> lines in the original
    file with this sorted set.

    This preserves all other content (comments, unrelated tags, etc.).
    """
    # Read the original SRDF
    orig_text = srdf_original.read_text(encoding="utf-8")
    orig_lines = orig_text.splitlines()

    # Find the block of <disable_collisions> lines in the original
    block_start, block_end, _ = extract_disable_collision_block(orig_lines)
    if block_start is None or block_end is None:
        print(
            "[ERROR] No <disable_collisions> block found in original SRDF. "
            "Cannot apply changes safely.",
            file=sys.stderr,
        )
        return

    # Build sorted collision lines from updated entries
    sorted_lines = [
        format_collision_line(a, b, updated_entries[(a, b)])
        for (a, b) in sorted(updated_entries.keys())
    ]

    # Construct the new file content:
    # - everything before the original block
    # - the new sorted block
    # - everything after the original block
    new_lines = []
    new_lines.extend(orig_lines[:block_start])
    new_lines.extend(sorted_lines)
    new_lines.extend(orig_lines[block_end + 1 :])

    srdf_original.write_text("\n".join(new_lines) + "\n", encoding="utf-8")
    print(f"[OK] Collision matrix updated and sorted in {srdf_original}")


# ---------------------------------------------------------------------------
# Main core logic
# ---------------------------------------------------------------------------


def run(args, prog_name: str, original_argv) -> int:
    # Resolve packages via ament
    try:
        pkg_urdf_share = Path(get_package_share_directory(args.package_urdf))
        pkg_srdf_share = Path(get_package_share_directory(args.package_srdf))
    except Exception as e:
        print(
            f"[ERROR] Could not resolve package share directory: {e}", file=sys.stderr
        )
        return 1

    if args.num_runs < 1:
        print("[ERROR] --num-runs must be >= 1", file=sys.stderr)
        return 1
    if args.num_samples < 1:
        print("[ERROR] --num-samples must be >= 1", file=sys.stderr)
        return 1
    if args.jobs < 1:
        print("[ERROR] --jobs must be >= 1", file=sys.stderr)
        return 1

    urdf_or_xacro = (pkg_urdf_share / args.urdf_path).resolve()
    srdf_input = (pkg_srdf_share / args.srdf_path).resolve()

    if not urdf_or_xacro.exists():
        print(f"[ERROR] URDF/Xacro not found: {urdf_or_xacro}", file=sys.stderr)
        return 1
    if not srdf_input.exists():
        print(f"[ERROR] SRDF not found: {srdf_input}", file=sys.stderr)
        return 1

    with tempfile.TemporaryDirectory() as tmpdir_str:
        tmpdir = Path(tmpdir_str)

        # Convert Xacro if needed
        if urdf_or_xacro.suffix == ".xacro":
            urdf_path = tmpdir / "robot.urdf"
            print(f"[INFO] Generating URDF from Xacro: {urdf_or_xacro}")
            generate_urdf_from_xacro(urdf_or_xacro, args.xacro_arg, urdf_path)
        else:
            urdf_path = urdf_or_xacro

        # Prepare SRDF temp input
        srdf_tmp_in = tmpdir / "input.srdf"
        shutil.copy2(srdf_input, srdf_tmp_in)

        # Run collision updater N times (optionally in parallel) and collect results
        num_runs = args.num_runs
        jobs = min(args.jobs, num_runs)

        def do_run(i: int) -> tuple[dict, dict]:
            """Return (disable_collisions_dict, named_pose_hits_dict)."""
            srdf_tmp_out = tmpdir / f"updated_{i}.srdf"
            print(
                f"[INFO] Running collision matrix updater (run {i + 1}/{num_runs})..."
            )
            _, stderr = run_collision_updater(
                urdf_path,
                srdf_tmp_in,
                srdf_tmp_out,
                args.num_samples,
                named_poses=args.named_poses,
            )
            result = parse_disable_collisions(srdf_tmp_out)
            hits = parse_named_pose_hits(stderr) if args.named_poses else {}
            print(f"[INFO]   Run {i + 1}: {len(result)} disable_collisions entries")
            return result, hits

        if jobs == 1:
            all_pairs = [do_run(i) for i in range(num_runs)]
        else:
            print(f"[INFO] Running {num_runs} runs with up to {jobs} in parallel.")
            with ThreadPoolExecutor(max_workers=jobs) as pool:
                all_pairs = list(pool.map(do_run, range(num_runs)))

        all_results = [r for r, _ in all_pairs]
        # Named-pose hits are deterministic across runs; take run 0.
        named_pose_hits = all_pairs[0][1] if all_pairs else {}

        # Compute consensus (intersection of all runs, by pair)
        updated = compute_consensus(all_results)
        union_size = len(set().union(*(r.keys() for r in all_results)))
        print(
            f"[INFO] Consensus: {len(updated)} pairs in intersection "
            f"(out of {union_size} in union across {num_runs} run(s), "
            f"{union_size - len(updated)} borderline pairs eliminated)"
        )

        # Compare disable_collisions (by pair; reason is metadata)
        print("[INFO] Comparing SRDF collision entries...")
        original = parse_disable_collisions(srdf_tmp_in)

        original_pairs = set(original.keys())
        updated_pairs = set(updated.keys())
        missing = original_pairs - updated_pairs
        added = updated_pairs - original_pairs

        if not missing and not added:
            print("[OK] Collision matrix is up to date.")
            return 0

        print("[ERROR] Collision matrix differences detected:", file=sys.stderr)

        if missing:
            print(
                "\nMissing entries (in SRDF, but not in regenerated):",
                file=sys.stderr,
            )
            for a, b in sorted(missing):
                print(f"  {a} -- {b} (reason={original[(a, b)]})", file=sys.stderr)

        if added:
            print(
                "\nNew entries (regenerated but not in SRDF):",
                file=sys.stderr,
            )
            for a, b in sorted(added):
                print(f"  {a} -- {b} (reason={updated[(a, b)]})", file=sys.stderr)

            named_pose_added = [
                (a, b) for (a, b) in added if updated[(a, b)] == "NamedPose"
            ]
            if named_pose_added:
                print(
                    f"\n[WARN] Named-pose scan flagged {len(named_pose_added)} pair(s) "
                    f"not yet disabled (reason=NamedPose):",
                    file=sys.stderr,
                )
                for a, b in sorted(named_pose_added):
                    poses = named_pose_hits.get((a, b), [])
                    in_poses = f" (in pose: {', '.join(poses)})" if poses else ""
                    print(f"  {a} -- {b}{in_poses}", file=sys.stderr)

        if not args.fix:
            # Build a command the user can copy-paste to auto-fix the SRDF
            # Use the same entry point name and args, plus --fix --yes.
            fix_cmd = " ".join([prog_name, *list(original_argv), "--fix", "--yes"])
            print(
                "\nRun the following command to update the <disable_collisions> "
                "block in the SRDF to the regenerated, sorted version:\n"
                f"  {fix_cmd}",
                file=sys.stderr,
            )
            return 1

        # Fix mode: ask for confirmation (unless --yes)
        prompt = (
            f"\nApply regenerated collision matrix to original SRDF by "
            f"replacing and sorting the <disable_collisions> block?\n  {srdf_input}"
        )
        if not confirm(prompt, assume_yes=args.yes):
            print("\nAborting; SRDF was NOT modified.", file=sys.stderr)
            return 1

        try:
            apply_collision_matrix_changes(
                srdf_original=srdf_input,
                updated_entries=updated,
            )
        except Exception as e:
            print(
                f"[ERROR] Failed to apply changes to SRDF {srdf_input}: {e}",
                file=sys.stderr,
            )
            return 1

        return 0


def main(argv=None):
    if argv is None:
        argv = sys.argv[1:]

    args = parse_args(argv)
    prog_name = Path(sys.argv[0]).name or "moveit_collision_matrix_updater"
    sys.exit(run(args, prog_name, argv))


if __name__ == "__main__":
    main()
