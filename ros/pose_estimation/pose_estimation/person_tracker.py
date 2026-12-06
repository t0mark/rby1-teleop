"""사람 ID 추적기: 프레임 간 bbox IoU 매칭으로 ID를 유지하고, 단일 대상 ID를 고정해 추적한다."""
import numpy as np


class PersonTracker:
    """IoU 기반 다중 사람 ID 추적 + 대상(조작자) ID 고정.

    - 매 프레임 검출 bbox 를 기존 트랙과 IoU 로 매칭해 ID 를 유지한다.
    - 대상이 없을 때 화면에 사람이 한 명뿐이면 그 ID 를 대상으로 고정한다.
    - 대상 트랙이 max_missing_frames 동안 매칭되지 않으면 삭제되고 대상 고정이 풀린다.
    """

    def __init__(self, iou_threshold, max_missing_frames, logger):
        self._iou_threshold = iou_threshold
        self._max_missing_frames = max_missing_frames
        self._logger = logger

        # 트랙 상태: {track_id: {'box': xyxy, 'missing': 연속 미검출 프레임 수}}
        self._tracks = {}
        self._next_track_id = 0
        self._target_id = None

    @property
    def target_id(self):
        return self._target_id

    def update(self, boxes):
        """검출 bbox 목록으로 트랙을 갱신하고, 대상 bbox 의 인덱스(없으면 None)를 반환한다."""
        box_track_ids = self.match_tracks(boxes)

        # 매칭 안 된 트랙의 미검출 횟수 증가, 한도를 넘으면 삭제
        matched_track_ids = set(box_track_ids)
        for track_id in list(self._tracks.keys()):
            if track_id in matched_track_ids:
                continue
            self._tracks[track_id]['missing'] += 1
            if self._tracks[track_id]['missing'] > self._max_missing_frames:
                del self._tracks[track_id]
                if track_id == self._target_id:
                    self._logger.info(f'대상 ID {track_id} 사라짐 → 대상 해제')
                    self._target_id = None

        # 대상이 없고 화면에 사람이 한 명뿐이면 그 ID 를 대상으로 고정
        if self._target_id is None and len(box_track_ids) == 1:
            self._target_id = box_track_ids[0]
            self._logger.info(f'대상 ID {self._target_id} 고정')

        # 현재 프레임에서 대상 bbox 위치 반환
        if self._target_id in box_track_ids:
            return box_track_ids.index(self._target_id)
        return None

    def match_tracks(self, boxes):
        """IoU 가 큰 쌍부터 탐욕적으로 매칭하고, 매칭 안 된 bbox 에는 새 ID 를 부여한다."""
        track_ids = list(self._tracks.keys())
        box_track_ids = [None] * len(boxes)

        # IoU 행렬 계산 후 큰 값부터 매칭
        if track_ids and len(boxes) > 0:
            track_boxes = np.array([self._tracks[track_id]['box'] for track_id in track_ids])
            iou_matrix = compute_iou_matrix(np.asarray(boxes), track_boxes)
            used_tracks = set()
            for flat_index in np.argsort(-iou_matrix, axis=None):
                box_index, track_index = np.unravel_index(flat_index, iou_matrix.shape)
                if iou_matrix[box_index, track_index] < self._iou_threshold:
                    break
                if box_track_ids[box_index] is not None or track_index in used_tracks:
                    continue
                box_track_ids[box_index] = track_ids[track_index]
                used_tracks.add(track_index)

        # 매칭 결과 반영 (새 bbox 는 새 트랙 생성)
        for box_index, box in enumerate(boxes):
            if box_track_ids[box_index] is None:
                box_track_ids[box_index] = self._next_track_id
                self._next_track_id += 1
            self._tracks[box_track_ids[box_index]] = {'box': np.asarray(box, dtype=np.float64), 'missing': 0}

        return box_track_ids


def compute_iou_matrix(boxes_a, boxes_b):
    """xyxy bbox 두 묶음 사이의 IoU 행렬 (len(a), len(b)) 을 계산한다."""
    top_left = np.maximum(boxes_a[:, None, :2], boxes_b[None, :, :2])
    bottom_right = np.minimum(boxes_a[:, None, 2:], boxes_b[None, :, 2:])
    intersection = np.prod(np.clip(bottom_right - top_left, 0, None), axis=2)
    area_a = np.prod(boxes_a[:, 2:] - boxes_a[:, :2], axis=1)
    area_b = np.prod(boxes_b[:, 2:] - boxes_b[:, :2], axis=1)
    return intersection / (area_a[:, None] + area_b[None, :] - intersection + 1e-9)
