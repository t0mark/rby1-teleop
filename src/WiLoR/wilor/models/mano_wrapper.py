import torch
import numpy as np
import pickle
from typing import Optional
import smplx
import smplx.lbs
import torch.nn.functional as F
from smplx.lbs import transform_mat, vertices2joints
from smplx.utils import MANOOutput, to_tensor
from smplx.vertex_ids import vertex_ids

# 관절 개수별 기구학 트리(parents) 정수 리스트 (모델 로드 시 채움, WiLoR/Multi-HMR 이 smplx.lbs 에 두고 공유)
PARENT_INDEX_CACHE = smplx.lbs.__dict__.setdefault('PARENT_INDEX_CACHE', {})


def batch_rigid_transform_without_sync(rot_mats, joints, parents, dtype=torch.float32):
    """smplx.lbs.batch_rigid_transform 과 같은 계산.
    GPU parents 텐서를 원소마다 파이썬 인덱스로 쓰면 CPU-GPU 동기화가 생기므로 캐시한 정수 리스트를 사용한다."""
    # 처음 보는 기구학 트리(예: SMPL-X 55관절)는 한 번만 CPU 로 읽어 캐시
    if parents.shape[0] not in PARENT_INDEX_CACHE:
        PARENT_INDEX_CACHE[parents.shape[0]] = parents.tolist()
    parent_indices = PARENT_INDEX_CACHE[parents.shape[0]]

    joints = torch.unsqueeze(joints, dim=-1)

    rel_joints = joints.clone()
    rel_joints[:, 1:] -= joints[:, parents[1:]]

    transforms_mat = transform_mat(
        rot_mats.reshape(-1, 3, 3),
        rel_joints.reshape(-1, 3, 1)).reshape(-1, joints.shape[1], 4, 4)

    # 부모 관절 변환을 차례로 누적
    transform_chain = [transforms_mat[:, 0]]
    for i in range(1, len(parent_indices)):
        curr_res = torch.matmul(transform_chain[parent_indices[i]], transforms_mat[:, i])
        transform_chain.append(curr_res)

    transforms = torch.stack(transform_chain, dim=1)

    # 변환 행렬의 마지막 열이 자세가 적용된 관절 위치
    posed_joints = transforms[:, :, :3, 3]

    joints_homogen = F.pad(joints, [0, 0, 0, 1])

    rel_transforms = transforms - F.pad(
        torch.matmul(transforms, joints_homogen), [3, 0, 0, 0, 0, 0, 0, 0])

    return posed_joints, rel_transforms


# smplx 의 lbs 가 사용하는 함수를 동기화 없는 버전으로 교체
smplx.lbs.batch_rigid_transform = batch_rigid_transform_without_sync


class MANO(smplx.MANOLayer):
    def __init__(self, *args, joint_regressor_extra: Optional[str] = None, **kwargs):
        """
        Extension of the official MANO implementation to support more joints.
        Args:
            Same as MANOLayer.
            joint_regressor_extra (str): Path to extra joint regressor.
        """
        super(MANO, self).__init__(*args, **kwargs)
        PARENT_INDEX_CACHE[self.parents.shape[0]] = self.parents.tolist()
        mano_to_openpose = [0, 13, 14, 15, 16, 1, 2, 3, 17, 4, 5, 6, 18, 10, 11, 12, 19, 7, 8, 9, 20]

        #2, 3, 5, 4, 1
        if joint_regressor_extra is not None:
            self.register_buffer('joint_regressor_extra', torch.tensor(pickle.load(open(joint_regressor_extra, 'rb'), encoding='latin1'), dtype=torch.float32))
        self.register_buffer('extra_joints_idxs', to_tensor(list(vertex_ids['mano'].values()), dtype=torch.long))
        self.register_buffer('joint_map', torch.tensor(mano_to_openpose, dtype=torch.long))

    def forward(self, *args, **kwargs) -> MANOOutput:
        """
        Run forward pass. Same as MANO and also append an extra set of joints if joint_regressor_extra is specified.
        """
        mano_output = super(MANO, self).forward(*args, **kwargs)
        extra_joints = torch.index_select(mano_output.vertices, 1, self.extra_joints_idxs)
        joints = torch.cat([mano_output.joints, extra_joints], dim=1)
        joints = joints[:, self.joint_map, :]
        if hasattr(self, 'joint_regressor_extra'):
            extra_joints = vertices2joints(self.joint_regressor_extra, mano_output.vertices)
            joints = torch.cat([joints, extra_joints], dim=1)
        mano_output.joints = joints
        return mano_output
