"""고정 크기 입력 forward 를 CUDA 그래프로 캡처해 재생하는 래퍼 (커널 실행을 그래프 재생 하나로 묶어 CPU/GIL 점유 감소)."""
import torch
from torch.utils._pytree import tree_flatten, tree_unflatten


class CudaGraphForward:
    """첫 호출 입력 크기로 forward 를 캡처하고, 이후 같은 크기 입력은 그래프 재생으로 처리한다.

    - 입력/출력은 텐서 또는 텐서 튜플·리스트 (pytree) 를 지원한다.
    - 출력은 고정 버퍼라 다음 호출 때 덮어쓰이므로 호출 직후 사용해야 한다.
    - 크기가 다른 입력이 들어오면 원래 forward 로 실행한다.
    - 캡처(첫 호출)는 다른 스레드가 GPU 를 쓰지 않을 때 해야 한다.
    """

    def __init__(self, forward_function, name, logger, warmup_count=3):
        self._forward_function = forward_function
        self._name = name
        self._logger = logger
        self._warmup_count = warmup_count
        self._graph = None
        self._static_inputs = None
        self._static_output = None
        self._input_shapes = None

    def __call__(self, *args):
        input_tensors, input_spec = tree_flatten(args)
        input_shapes = [tuple(tensor.shape) for tensor in input_tensors]

        # 첫 호출: 현재 입력 크기로 캡처
        if self._graph is None:
            self.capture(input_tensors, input_spec, input_shapes)

        # 캡처와 다른 크기 입력은 원래 forward 로 실행
        if input_shapes != self._input_shapes:
            return self._forward_function(*args)

        # 고정 입력 버퍼에 복사 후 그래프 재생
        for static_input, input_tensor in zip(self._static_inputs, input_tensors):
            static_input.copy_(input_tensor)
        self._graph.replay()
        return self._static_output

    def capture(self, input_tensors, input_spec, input_shapes):
        """워밍업 후 고정 입력 버퍼로 forward 를 CUDA 그래프에 캡처한다."""
        self._static_inputs = [tensor.clone() for tensor in input_tensors]
        self._input_shapes = input_shapes
        static_args = tree_unflatten(self._static_inputs, input_spec)

        # 워밍업 (cuDNN 알고리즘 선택 등 캡처 전 1회성 작업 처리, 별도 스트림 권장)
        warmup_stream = torch.cuda.Stream()
        warmup_stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(warmup_stream), torch.no_grad():
            for _ in range(self._warmup_count):
                self._forward_function(*static_args)
        torch.cuda.current_stream().wait_stream(warmup_stream)

        # 캡처
        self._graph = torch.cuda.CUDAGraph()
        with torch.no_grad(), torch.cuda.graph(self._graph):
            self._static_output = self._forward_function(*static_args)
        self._logger.info(f'CUDA 그래프 캡처 완료: {self._name} (입력 {input_shapes})')
