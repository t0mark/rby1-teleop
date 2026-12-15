"""FAB MHR70 관절 인덱스 (fab.metadata.mhr70 순서, 사람 기준 좌/우): 전신 포즈를 쓰는 모듈이 공통으로 참조한다."""

# 얼굴
MHR70_NOSE = 0
MHR70_EAR = {'left': 3, 'right': 4}

# 몸통·팔
MHR70_SHOULDER = {'left': 5, 'right': 6}
MHR70_ELBOW = {'left': 7, 'right': 8}
MHR70_HIP = {'left': 9, 'right': 10}
MHR70_WRIST = {'left': 62, 'right': 41}
MHR70_NECK = 69

# 손가락 뿌리 (MCP = third_joint)
MHR70_HAND_MCP = {
    'left': {'index': 49, 'middle': 53, 'pinky': 61},
    'right': {'index': 28, 'middle': 32, 'pinky': 40},
}
