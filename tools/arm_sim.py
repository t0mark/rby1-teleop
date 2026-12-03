"""팔 원격조작 오프라인 시뮬레이터: 사람 손 레퍼런스를 실제 팔 리타게팅·도달 범위 제한·IK에 넣고 결과를 이미지로 저장한다.

흐름 (주기 SIM_DT_S):
    레퍼런스 키프레임 보간 → 공통 샘플(로봇 좌표) → ArmRetargeter.map → 손 TCP 목표
        → (수정 방식) 손목 중심 도달 범위 제한 → ArmIkSolver.solve → 명령 관절각
        → 로봇 근사 모델(관절별 속도 상한 --plant-vel로 명령을 따라감) → 측정 관절각
        → 추적 오차 > CONTROL_MAX_TRACKING_ERR 이면 재동기화 (기존 방식은 앵커도 다시 잡음)
두 방식(기존: 재동기화 시 앵커 재설정·범위 제한 없음 / 수정: 앵커 유지·범위 제한)을 같은 레퍼런스로 돌려 비교한다.

출력 (--out/<레퍼런스 이름>/): timeline.png(손 위치 오차·높이), joints.png(관절각·IK 한계), snapshots.png(시점별 팔 자세)

사용법 (robot 컨테이너, 저장소 루트에서, matplotlib 필요):
    python tools/arm_sim.py tools/references/test.yaml [--plant-vel 1.2] [--fixed-orientation] [--out _tmp/arm_sim]
"""

import argparse
import logging
import sys
from pathlib import Path

# 저장소 루트를 모듈 탐색 경로에 추가 (teleop 패키지 import용)
REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.spatial.transform import Rotation as R

from teleop.ik.ik_solver import ArmIkSolver
from teleop.net.arm_retargeter import ArmRetargeter
from teleop.robot.robot_model import RobotModel
from teleop.utils import config
from teleop.utils.transforms import pose_to_se3, se3_to_pose

logger = logging.getLogger("arm_sim")

SIDES = ("right", "left")
# 시뮬레이션 주기(초): 로봇 제어 주기와 같다
SIM_DT_S = 1.0 / config.CONTROL_RATE_HZ
# 비교할 방식: (이름, 재동기화 시 앵커 재설정 여부, 도달 범위 제한 여부)
MODES = (("기존", True, False), ("수정", False, True))
# 팔꿈치가 거의 펴졌다고 보는 arm_3 각도(rad, 이보다 크면 펴짐)
ELBOW_STRAIGHT_RAD = -0.55


def load_reference(path: Path) -> dict:
    """레퍼런스 yaml을 읽어 {name, duration, shoulders, times, hands{side: (N,3)}}로 반환한다."""
    with open(path, encoding="utf-8") as reference_file:
        raw = yaml.safe_load(reference_file)

    # 키프레임을 시각 순서 배열로 정리
    keyframes = sorted(raw["keyframes"], key=lambda keyframe: keyframe["t"])
    return {
        "name": raw.get("name", path.stem),
        "duration": float(raw.get("duration", keyframes[-1]["t"])),
        "shoulders": {side: np.asarray(raw["shoulders"][side], dtype=float) for side in SIDES},
        "times": np.array([keyframe["t"] for keyframe in keyframes], dtype=float),
        "hands": {side: np.array([keyframe[side] for keyframe in keyframes], dtype=float) for side in SIDES},
    }


def interpolate_hand(reference: dict, side: str, t: float) -> np.ndarray:
    """시각 t의 손 위치를 키프레임 사이 smoothstep 보간으로 반환한다."""
    times, positions = reference["times"], reference["hands"][side]

    # 범위 밖이면 양 끝 키프레임
    if t <= times[0]:
        return positions[0].copy()
    if t >= times[-1]:
        return positions[-1].copy()

    # 구간 찾기와 smoothstep 가중치
    segment = int(np.searchsorted(times, t) - 1)
    ratio = (t - times[segment]) / (times[segment + 1] - times[segment])
    weight = ratio * ratio * (3.0 - 2.0 * ratio)
    return positions[segment] * (1.0 - weight) + positions[segment + 1] * weight


def hand_rotation(reference: dict, side: str, hand_pos: np.ndarray) -> np.ndarray:
    """손 방향 근사 회전(3x3)을 반환한다: 열 = [어깨→손 방향, 손바닥 법선, 둘의 외적]."""
    # 어깨 → 손 방향
    pointing = hand_pos - reference["shoulders"][side]
    pointing = pointing / np.linalg.norm(pointing)

    # 손바닥 법선: 전방축(앞을 가리키면 상방축)과 직교하는 몸 안쪽 방향
    reference_axis = np.array([1.0, 0.0, 0.0]) if abs(pointing[0]) < 0.9 else np.array([0.0, 0.0, 1.0])
    palm = np.cross(pointing, reference_axis)
    palm = palm / np.linalg.norm(palm)
    if side == "left":
        palm = -palm
    return np.column_stack([pointing, palm, np.cross(pointing, palm)])


def clamp_to_reach(wrist_reach: dict, side: str, flange_pos: np.ndarray) -> tuple[np.ndarray, bool]:
    """손목 중심 목표를 어깨 기준 도달 거리 범위(여유 포함) 안으로 자른다 (robot_controller와 같은 규칙). 반환: (위치, 잘렸는지)."""
    shoulder_pos, min_reach, max_reach = wrist_reach[side]
    offset = flange_pos - shoulder_pos
    distance = float(np.linalg.norm(offset))
    allowed_distance = float(np.clip(distance, min_reach + config.ARM_REACH_MARGIN_M, max_reach - config.ARM_REACH_MARGIN_M))
    if distance < 1e-9 or allowed_distance == distance:
        return flange_pos, False
    return shoulder_pos + offset * (allowed_distance / distance), True


def tcp_poses(robot_model: RobotModel, q: np.ndarray) -> dict:
    """축소 모델 q의 손별 손 TCP 포즈 {side: {"wrist": (pos, quat)}}를 반환한다 (리타게터 입력 형식)."""
    frames = robot_model.fk_frames(q)
    return {side: {"wrist": frames[side]["wrist"]} for side in SIDES}


def simulate(robot_model: RobotModel, reference: dict, reanchor_on_resync: bool, use_reach_clamp: bool,
             plant_vel: float, fixed_orientation: bool) -> dict:
    """한 방식으로 레퍼런스 전체를 시뮬레이션하고 시계열 기록을 반환한다."""
    solver = ArmIkSolver(robot_model)
    retargeter = ArmRetargeter()
    flange_to_tcp = robot_model.flange_to_tcp()
    wrist_reach = robot_model.wrist_reach()
    arm_q_indices = robot_model.arm_q_indices()
    ik_lower, ik_upper = robot_model.joint_bounds()

    # 명령·측정 관절각 (ready에서 시작)
    q_command = robot_model.q_ready.copy()
    q_measured = q_command.copy()

    # 이상적 목표: 처음 앵커 그대로 사람 손 델타만 옮긴 손 TCP 위치 (재동기화·제한 없음)
    initial_tcp = {side: robot_model.fk_frames(q_command)[side]["wrist"][0].copy() for side in SIDES}
    initial_hand = {side: interpolate_hand(reference, side, 0.0) for side in SIDES}
    initial_rotation = {side: hand_rotation(reference, side, initial_hand[side]) for side in SIDES}

    # 시계열 기록
    step_count = int(round(reference["duration"] / SIM_DT_S))
    record = {
        "t": np.arange(step_count) * SIM_DT_S,
        "ideal": {side: np.zeros((step_count, 3)) for side in SIDES},
        "robot": {side: np.zeros((step_count, 3)) for side in SIDES},
        "q": np.zeros((step_count, len(q_command))),
        "resync_t": [],
        "clamp_t": {side: [] for side in SIDES},
        "joint_index": arm_q_indices,
        "ik_bounds": (ik_lower, ik_upper),
    }

    for step in range(step_count):
        t = step * SIM_DT_S

        # 사람 손 샘플 (로봇 좌표, 항상 추종)
        hands = {}
        for side in SIDES:
            hand_pos = interpolate_hand(reference, side, t)
            rotation = initial_rotation[side] if fixed_orientation else hand_rotation(reference, side, hand_pos)
            hands[side] = {"pos": hand_pos.tolist(), "quat": R.from_matrix(rotation).as_quat().tolist(), "follow": True}
            record["ideal"][side][step] = initial_tcp[side] + (hand_pos - initial_hand[side])
        sample = {"hands": hands, "body": {}}

        # 리타게팅 (현재 IK 상태 = vr이 받는 arm_state 기준)
        tcp_targets = retargeter.map(sample, tcp_poses(robot_model, q_command))

        # 손 TCP 목표 → 손목 중심 → (수정 방식) 도달 범위 제한 → 손 TCP 목표
        ik_targets = {}
        for side in SIDES:
            tcp = pose_to_se3(tcp_targets[side]["wrist_pos"], tcp_targets[side]["wrist_quat"])
            flange_pos, flange_quat = se3_to_pose(tcp @ np.linalg.inv(flange_to_tcp[side]))
            if use_reach_clamp:
                flange_pos, clamped = clamp_to_reach(wrist_reach, side, np.asarray(flange_pos))
                if clamped:
                    record["clamp_t"][side].append(t)
            wrist_pos, wrist_quat = se3_to_pose(pose_to_se3(flange_pos, flange_quat) @ flange_to_tcp[side])
            ik_targets[side] = {"wrist_pos": wrist_pos, "wrist_quat": wrist_quat}

        # IK 명령과 로봇 근사 모델 (관절별 속도 상한으로 명령을 따라감)
        q_command = solver.solve(ik_targets, SIM_DT_S)
        q_measured = q_measured + np.clip(q_command - q_measured, -plant_vel * SIM_DT_S, plant_vel * SIM_DT_S)

        # 추적 오차 초과 시 재동기화 (기존 방식은 앵커도 다시 잡는다)
        if np.max(np.abs(q_command - q_measured)) > config.CONTROL_MAX_TRACKING_ERR:
            solver.sync(q_measured)
            q_command = q_measured.copy()
            record["resync_t"].append(t)
            if reanchor_on_resync:
                retargeter.disengage_all()

        # 측정 자세 기록
        frames = robot_model.fk_frames(q_measured)
        for side in SIDES:
            record["robot"][side][step] = frames[side]["wrist"][0]
        record["q"][step] = q_measured
    return record


def summarize(name: str, record: dict) -> dict:
    """방식별 요약(손 위치 오차 평균·95%, 재동기화 수, 범위 제한 시간, 팔꿈치 펴짐 시간)을 로그로 남기고 반환한다."""
    errors = np.concatenate([np.linalg.norm(record["robot"][side] - record["ideal"][side], axis=1) for side in SIDES]) * 100
    elbow_indices = [record["joint_index"][f"{side}_arm_3"] for side in SIDES]
    elbow_straight_s = float(np.sum(record["q"][:, elbow_indices] > ELBOW_STRAIGHT_RAD)) * SIM_DT_S
    clamp_s = sum(len(times) for times in record["clamp_t"].values()) * SIM_DT_S
    summary = {
        "mean_cm": float(errors.mean()),
        "p95_cm": float(np.percentile(errors, 95)),
        "resyncs": len(record["resync_t"]),
        "clamp_s": clamp_s,
        "elbow_straight_s": elbow_straight_s,
    }
    logger.info(
        f"{name}: 손 위치 오차 평균 {summary['mean_cm']:.1f} cm·95% {summary['p95_cm']:.1f} cm, "
        f"재동기화 {summary['resyncs']}회, 범위 제한 {clamp_s:.1f} 팔·초, 팔꿈치 펴짐 {elbow_straight_s:.1f} 팔·초"
    )
    return summary


def plot_timeline(records: dict, summaries: dict, out_dir: Path, title: str):
    """손별 위치 오차와 손 높이(사람 이상 목표 vs 로봇)를 시간축 그래프로 저장한다. 반환값 없음."""
    figure, axes = plt.subplots(4, 1, figsize=(14, 13), sharex=True)
    colors = {"기존": "tab:red", "수정": "tab:blue"}

    for row, side in enumerate(SIDES):
        # 손 위치 오차 (로봇 손 TCP - 이상 목표)
        error_axis = axes[row * 2]
        for name, record in records.items():
            error_cm = np.linalg.norm(record["robot"][side] - record["ideal"][side], axis=1) * 100
            error_axis.plot(record["t"], error_cm, color=colors[name], label=f"{name}")
            for resync_t in record["resync_t"]:
                error_axis.axvline(resync_t, color=colors[name], alpha=0.25, linewidth=0.8)
        error_axis.set_ylabel(f"{side} 손 위치 오차 (cm)")
        error_axis.legend(loc="upper left")
        error_axis.grid(alpha=0.3)

        # 손 높이 (이상 목표 vs 로봇), 수정 방식의 범위 제한 구간 표시
        height_axis = axes[row * 2 + 1]
        any_record = next(iter(records.values()))
        height_axis.plot(any_record["t"], any_record["ideal"][side][:, 2], color="black", linestyle="--", label="사람 손 (이상 목표)")
        for name, record in records.items():
            height_axis.plot(record["t"], record["robot"][side][:, 2], color=colors[name], label=f"로봇 손 ({name})")
        clamp_times = records["수정"]["clamp_t"][side]
        if clamp_times:
            height_axis.scatter(clamp_times, np.full(len(clamp_times), height_axis.get_ylim()[0]), s=2, color="tab:orange", label="범위 제한 (수정)")
        height_axis.set_ylabel(f"{side} 손 높이 z (m)")
        height_axis.legend(loc="upper left", fontsize=8)
        height_axis.grid(alpha=0.3)

    # 제목에 방식별 요약
    summary_text = " / ".join(
        f"{name}: 평균 {summary['mean_cm']:.1f} cm, 재동기화 {summary['resyncs']}회, 팔꿈치 펴짐 {summary['elbow_straight_s']:.1f} 팔·초"
        for name, summary in summaries.items()
    )
    axes[-1].set_xlabel("시각 (초, 제어 시작 기준) — 세로선: 재동기화")
    figure.suptitle(f"{title}\n{summary_text}", fontsize=11)
    figure.tight_layout()
    figure.savefig(out_dir / "timeline.png", dpi=110)
    plt.close(figure)


def plot_joints(records: dict, out_dir: Path, title: str):
    """양팔 arm_0~5 관절각과 IK 한계를 시간축 그래프로 저장한다 (수정 실선, 기존 점선). 반환값 없음."""
    figure, axes = plt.subplots(6, 2, figsize=(15, 15), sharex=True)
    any_record = next(iter(records.values()))
    ik_lower, ik_upper = any_record["ik_bounds"]

    for column, side in enumerate(SIDES):
        for joint in range(6):
            axis = axes[joint, column]
            q_index = any_record["joint_index"][f"{side}_arm_{joint}"]

            # IK 한계 (그래프 범위 안에 들어오는 쪽만 선으로)
            for bound in (ik_lower[q_index], ik_upper[q_index]):
                if abs(bound) < 3.0:
                    axis.axhline(np.degrees(bound), color="gray", linestyle=":", linewidth=1.2)

            # 방식별 관절각
            for name, style in (("수정", "-"), ("기존", "--")):
                axis.plot(records[name]["t"], np.degrees(records[name]["q"][:, q_index]), linestyle=style,
                          color="tab:blue" if name == "수정" else "tab:red", label=name, linewidth=1.0)
            axis.set_ylabel(f"{side}_arm_{joint} (°)")
            axis.grid(alpha=0.3)
            if joint == 0:
                axis.legend(loc="upper left", fontsize=8)

    axes[-1, 0].set_xlabel("시각 (초)")
    axes[-1, 1].set_xlabel("시각 (초)")
    figure.suptitle(f"{title} — 관절각 (회색 점선: IK 한계)", fontsize=11)
    figure.tight_layout()
    figure.savefig(out_dir / "joints.png", dpi=100)
    plt.close(figure)


def plot_snapshots(robot_model: RobotModel, reference: dict, records: dict, out_dir: Path, title: str):
    """레퍼런스 키프레임 시각들의 팔 자세를 정면(y-z)에서 본 막대 그림으로 저장한다. 반환값 없음."""
    # 키프레임 시각 중 전체 구간에서 고르게 최대 10개
    keyframe_times = [t for t in reference["times"] if 0.0 < t < reference["duration"]]
    pick_indices = np.unique(np.linspace(0, len(keyframe_times) - 1, min(10, len(keyframe_times))).round().astype(int))
    snapshot_times = [keyframe_times[index] for index in pick_indices]
    figure, axes = plt.subplots(2, (len(snapshot_times) + 1) // 2, figsize=(4.0 * ((len(snapshot_times) + 1) // 2), 9))
    axes = np.atleast_1d(axes).ravel()
    colors = {"기존": "tab:red", "수정": "tab:blue"}

    for axis, snapshot_t in zip(axes, snapshot_times):
        for name, record in records.items():
            step = min(int(round(snapshot_t / SIM_DT_S)), len(record["t"]) - 1)
            frames = robot_model.fk_frames(record["q"][step])

            # 팔 막대: 어깨 → 팔꿈치 → 손목 중심 → 손 TCP (정면에서 본 y-z, 로봇을 마주 본 방향)
            for side in SIDES:
                chain = np.array([frames[side][key][0] for key in ("shoulder", "elbow", "flange", "wrist")])
                axis.plot(-chain[:, 1], chain[:, 2], "-o", color=colors[name], markersize=3, linewidth=2,
                          label=name if side == "right" else None)

        # 사람 손 이상 목표
        any_record = next(iter(records.values()))
        step = min(int(round(snapshot_t / SIM_DT_S)), len(any_record["t"]) - 1)
        for side in SIDES:
            ideal = any_record["ideal"][side][step]
            axis.plot(-ideal[1], ideal[2], "k*", markersize=12, label="사람 손 목표" if side == "right" else None)

        axis.set_title(f"t = {snapshot_t:.1f} s")
        axis.set_xlim(-1.0, 1.0)
        axis.set_ylim(0.3, 2.2)
        axis.set_aspect("equal")
        axis.grid(alpha=0.3)
        axis.legend(loc="lower center", fontsize=7)

    # 남는 칸 숨김
    for axis in axes[len(snapshot_times):]:
        axis.axis("off")
    figure.suptitle(f"{title} — 정면에서 본 팔 자세 (화면 왼쪽 = 로봇 오른팔)", fontsize=11)
    figure.tight_layout()
    figure.savefig(out_dir / "snapshots.png", dpi=100)
    plt.close(figure)


def setup_korean_font():
    """설치된 한글 폰트가 있으면 matplotlib 기본 폰트로 지정한다. 반환값 없음."""
    from matplotlib import font_manager

    # 저장소 _tmp 폰트 폴더 포함 한글 폰트 탐색
    font_candidates = sorted((REPO_ROOT / "_tmp" / "viz" / "fonts").glob("*Regular.tt[cf]")) + sorted(Path("/usr/share/fonts").rglob("*CJK*"))
    for font_path in font_candidates:
        font_manager.fontManager.addfont(str(font_path))
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=str(font_path)).get_name()
        plt.rcParams["axes.unicode_minus"] = False
        return
    logger.warning("한글 폰트를 찾지 못함 — 그래프 글자가 깨질 수 있음")


def main():
    """레퍼런스를 두 방식으로 시뮬레이션하고 결과 이미지를 저장한다. 반환값 없음."""
    parser = argparse.ArgumentParser(description="팔 원격조작 오프라인 시뮬레이터")
    parser.add_argument("reference", type=Path, help="사람 손 레퍼런스 yaml")
    parser.add_argument("--plant-vel", type=float, default=1.2, help="로봇 근사 모델의 관절 속도 상한(rad/s)")
    parser.add_argument("--fixed-orientation", action="store_true", help="사람 손 방향을 처음 값으로 고정 (손을 비틀지 않는 경우)")
    parser.add_argument("--out", type=Path, default=REPO_ROOT / "_tmp" / "arm_sim", help="출력 상위 폴더")
    args = parser.parse_args()

    # 로그·폰트 설정 (이 도구 로그만 출력, 모델·IK·리타게팅·Pink 한계 경고는 숨김)
    logging.basicConfig(level=logging.ERROR, format="%(asctime)s - %(levelname)-8s - %(name)s - %(message)s")
    logger.setLevel(logging.INFO)
    setup_korean_font()

    # 모델·레퍼런스 로드
    robot_model = RobotModel(config.RBY1_URDF)
    reference = load_reference(args.reference)
    suffix = "_fixed_orientation" if args.fixed_orientation else ""
    out_dir = args.out / f"{reference['name']}{suffix}"
    out_dir.mkdir(parents=True, exist_ok=True)
    logger.info(
        f"레퍼런스 {reference['name']}: {reference['duration']:.1f}초, 키프레임 {len(reference['times'])}개, "
        f"로봇 근사 속도 {args.plant_vel} rad/s, 손 방향 {'고정' if args.fixed_orientation else '어깨→손 근사'}"
    )

    # 방식별 시뮬레이션과 요약
    records, summaries = {}, {}
    for name, reanchor_on_resync, use_reach_clamp in MODES:
        records[name] = simulate(robot_model, reference, reanchor_on_resync, use_reach_clamp, args.plant_vel, args.fixed_orientation)
        summaries[name] = summarize(name, records[name])

    # 이미지 저장
    title = f"{reference['name']} (로봇 근사 속도 {args.plant_vel} rad/s{', 손 방향 고정' if args.fixed_orientation else ''})"
    plot_timeline(records, summaries, out_dir, title)
    plot_joints(records, out_dir, title)
    plot_snapshots(robot_model, reference, records, out_dir, title)
    logger.info(f"결과 이미지 저장: {out_dir}")


if __name__ == "__main__":
    main()
