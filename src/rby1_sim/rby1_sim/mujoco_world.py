"""MuJoCo 픽앤플레이스 장면: 모델 로드, 물리 진행, 몸 관절·손가락 서보 목표, 측정값, 장면 초기화.

몸 관절(토르소 6·양팔 7·머리 2)은 관절 이름과 같은 이름의 위치 서보로 구동한다 (중력 보상은 모델 gravcomp).
손가락은 Inspire 굽힘 0(펼침)~1(굽힘) 6개 [little, ring, middle, index, thumb_bend, thumb_rotate] 를
손 모델 관절각으로 바꿔 서보 목표로 쓰고, 측정값은 관절각을 다시 굽힘으로 바꾼다.
ROS 스레드와 물리 스레드가 함께 쓰므로 모든 접근은 락 안에서 한다.
"""
import threading

import mujoco
import numpy as np

# 몸 관절 (실제 로봇 명령 관절과 같은 이름·순서)
BODY_JOINT_NAMES = (
    tuple(f'torso_{index}' for index in range(6))
    + tuple(f'right_arm_{index}' for index in range(7))
    + tuple(f'left_arm_{index}' for index in range(7))
    + ('head_0', 'head_1'))

# 베이스 앞뒤 이동 관절·서보 이름 (테이블에서 물러나기·다가가기)
BASE_JOINT_NAME = 'base_x'

# 손 구분, Inspire 손가락 순서
HAND_SIDES = ('left', 'right')
FINGER_NAMES = ('little', 'ring', 'middle', 'index', 'thumb_bend', 'thumb_rotate')
BENDING_FINGERS = ('little', 'ring', 'middle', 'index')

# 손가락 서보 토크 → 손끝 힘 환산 팔 길이 [m], 힘 단위 환산 (N → g)
FINGER_FORCE_LEVER = 0.05
NEWTON_TO_GRAM = 1000.0 / 9.81


class MujocoWorld:
    """MuJoCo 모델·데이터를 소유하고 서보 목표 설정, 물리 진행, 측정값 조회를 락으로 보호한다."""

    def __init__(self, scene_path, initial_body_positions, initial_base_position, logger):
        self._logger = logger
        self._lock = threading.Lock()

        # 모델·데이터 로드
        self._model = mujoco.MjModel.from_xml_path(scene_path)
        self._data = mujoco.MjData(self._model)

        # 몸 관절 qpos·qvel 주소, 서보 번호
        self._body_qpos_addresses = np.array(
            [self._model.jnt_qposadr[self._model.joint(name).id] for name in BODY_JOINT_NAMES])
        self._body_qvel_addresses = np.array(
            [self._model.jnt_dofadr[self._model.joint(name).id] for name in BODY_JOINT_NAMES])
        self._body_actuator_ids = np.array([self._model.actuator(name).id for name in BODY_JOINT_NAMES])

        # 베이스 앞뒤 관절 qpos 주소, 서보 번호
        self._base_qpos_address = self._model.jnt_qposadr[self._model.joint(BASE_JOINT_NAME).id]
        self._base_actuator_id = self._model.actuator(BASE_JOINT_NAME).id

        # 손별 손가락 관절 (굽힘 순서대로: 네 손가락 근위, 엄지 굽힘 = thumb_distal, 엄지 회전 = thumb_yaw)
        self._finger_joint_names = {
            side: [f'{side}_{finger}_proximal_joint' for finger in BENDING_FINGERS]
            + [f'{side}_thumb_distal_joint', f'{side}_thumb_yaw_joint']
            for side in HAND_SIDES}
        self._finger_qpos_addresses = {
            side: np.array([self._model.jnt_qposadr[self._model.joint(name).id] for name in joint_names])
            for side, joint_names in self._finger_joint_names.items()}
        # 좌우 거울상 모델의 동일한 구동 범위를 MJCF에서 읽는다
        limits = np.array([self._model.joint(name).range for name in self._finger_joint_names['left']])
        self._finger_lower, self._finger_upper = limits.T

        self._finger_actuator_ids = {
            side: np.array([self._model.actuator(name).id for name in joint_names])
            for side, joint_names in self._finger_joint_names.items()}

        # 손목 힘 센서 주소 (힘, 토크)
        self._ft_sensor_addresses = {
            side: (self._model.sensor_adr[self._model.sensor(f'{side}_ft_force').id],
                   self._model.sensor_adr[self._model.sensor(f'{side}_ft_torque').id])
            for side in HAND_SIDES}

        # 초기 자세: 베이스 위치, 몸 관절, 손 펼침, 서보 목표도 같은 값
        self._data.qpos[self._base_qpos_address] = initial_base_position
        self._base_origin = initial_base_position
        self._base_dof = self._model.joint(BASE_JOINT_NAME).dofadr[0]
        self._torso = np.array(initial_body_positions[:6], dtype=float)
        self._data.qpos[self._body_qpos_addresses] = initial_body_positions
        self._data.ctrl[self._body_actuator_ids] = initial_body_positions
        for side in HAND_SIDES:
            open_angles = self.bends_to_finger_angles(np.zeros(len(FINGER_NAMES)))
            self._data.qpos[self._finger_qpos_addresses[side]] = open_angles
            self._data.ctrl[self._finger_actuator_ids[side]] = open_angles
        # 펼침 하한이 음수인 연동 관절도 같은 자세에서 시작한다
        for index in range(self._model.neq):
            if self._model.eq_type[index] == mujoco.mjtEq.mjEQ_JOINT:
                child = self._model.jnt_qposadr[self._model.eq_obj1id[index]]
                parent = self._model.jnt_qposadr[self._model.eq_obj2id[index]]
                self._data.qpos[child] = self._model.eq_data[index, 1] * self._data.qpos[parent]
        mujoco.mj_forward(self._model, self._data)

        # 장면 초기화용 자유 물체 초기 상태
        self._free_joint_states = []
        for joint_index in range(self._model.njnt):
            if self._model.jnt_type[joint_index] == mujoco.mjtJoint.mjJNT_FREE:
                qpos_address = self._model.jnt_qposadr[joint_index]
                qvel_address = self._model.jnt_dofadr[joint_index]
                self._free_joint_states.append(
                    (qpos_address, qvel_address, self._data.qpos[qpos_address:qpos_address + 7].copy()))

        self._logger.info(
            f'MuJoCo 장면 로드: {scene_path} (관절 {self._model.njnt}, 서보 {self._model.nu}, '
            f'물체 {len(self._free_joint_states)}개, 스텝 {self._model.opt.timestep * 1000:.1f} ms)')

    @property
    def model(self):
        return self._model

    @property
    def data(self):
        return self._data

    @property
    def lock(self):
        return self._lock

    @property
    def timestep(self):
        return self._model.opt.timestep

    @property
    def sim_time(self):
        return self._data.time

    def step(self):
        """물리를 한 스텝 진행한다."""
        with self._lock:
            mujoco.mj_step(self._model, self._data)
            # 고정된 토르소는 외력으로 자세가 누적 변경되지 않게 한다.
            self._data.qpos[self._body_qpos_addresses[:6]] = self._torso
            self._data.qvel[self._body_qvel_addresses[:6]] = 0.0

    def set_body_targets(self, joint_names, positions):
        """몸 관절 서보 목표 [rad] 를 이름별로 설정한다 (모르는 이름은 무시). 반환: 설정한 관절 수."""
        target_count = 0
        with self._lock:
            for joint_name, position in zip(joint_names, positions):
                if joint_name not in BODY_JOINT_NAMES[6:]:
                    continue
                self._data.ctrl[self._body_actuator_ids[BODY_JOINT_NAMES.index(joint_name)]] = position
                target_count += 1
        return target_count

    def set_base_velocity(self, speed):
        with self._lock:
            self._data.ctrl[self._base_actuator_id] = speed if np.isfinite(speed) else 0.0

    def wheel_state(self):
        """직진 슬라이드의 위치와 속도를 -Y축 바퀴 각도와 각속도로 환산한다."""
        with self._lock:
            distance = self._data.qpos[self._base_qpos_address] - self._base_origin
            return float(-distance / 0.1), float(-self._data.qvel[self._base_dof] / 0.1)

    def base_position(self):
        """베이스 앞뒤 측정 위치 [m] 를 반환한다."""
        with self._lock:
            return float(self._data.qpos[self._base_qpos_address])

    def hold_body_pose(self):
        """몸 관절 서보 목표를 현재 측정 자세로 맞춰 제자리에 세운다."""
        with self._lock:
            self._data.ctrl[self._body_actuator_ids] = self._data.qpos[self._body_qpos_addresses]

    def body_joint_state(self):
        """몸 관절 (위치 [rad], 속도 [rad/s], 서보 토크 [Nm]) 배열을 반환한다 (BODY_JOINT_NAMES 순서)."""
        with self._lock:
            return (self._data.qpos[self._body_qpos_addresses].copy(),
                    self._data.qvel[self._body_qvel_addresses].copy(),
                    self._data.actuator_force[self._body_actuator_ids].copy())

    def bends_to_finger_angles(self, bends):
        """Inspire 굽힘 6개 (0~1) → 손 모델 관절각 [rad] (근위 네 손가락, 엄지 굽힘, 엄지 회전)."""
        bends = np.clip(np.asarray(bends, dtype=float), 0.0, 1.0)
        return self._finger_lower + bends * (self._finger_upper - self._finger_lower)

    def finger_angles_to_bends(self, angles):
        """측정 관절각을 구동 범위 기준 굽힘으로 변환한다."""
        return np.clip((angles - self._finger_lower) / (self._finger_upper - self._finger_lower), 0.0, 1.0)

    def set_hand_bends(self, side, bends):
        """한 손 굽힘 6개 (0~1) 를 손가락 서보 목표로 설정한다."""
        finger_angles = self.bends_to_finger_angles(bends)
        with self._lock:
            self._data.ctrl[self._finger_actuator_ids[side]] = finger_angles

    def hand_state(self, side):
        """한 손 (측정 굽힘 6개 0~1, 손가락 힘 6개 [g]) 를 반환한다."""
        with self._lock:
            finger_angles = self._data.qpos[self._finger_qpos_addresses[side]].copy()
            finger_torques = self._data.actuator_force[self._finger_actuator_ids[side]].copy()
        finger_forces = np.abs(finger_torques) / FINGER_FORCE_LEVER * NEWTON_TO_GRAM
        return self.finger_angles_to_bends(finger_angles), finger_forces

    def ft_sensor(self, side):
        """한 손목 힘 센서 (힘 [N] 3개, 토크 [Nm] 3개) 를 반환한다 (센서 site 좌표)."""
        force_address, torque_address = self._ft_sensor_addresses[side]
        with self._lock:
            return (self._data.sensordata[force_address:force_address + 3].copy(),
                    self._data.sensordata[torque_address:torque_address + 3].copy())

    def reset_scene(self):
        """자유 물체(블록)를 처음 위치로 되돌리고 멈춘다 (로봇은 그대로)."""
        with self._lock:
            for qpos_address, qvel_address, initial_qpos in self._free_joint_states:
                self._data.qpos[qpos_address:qpos_address + 7] = initial_qpos
                self._data.qvel[qvel_address:qvel_address + 6] = 0.0
            mujoco.mj_forward(self._model, self._data)
        self._logger.info(f'장면 초기화: 물체 {len(self._free_joint_states)}개 처음 위치로')
