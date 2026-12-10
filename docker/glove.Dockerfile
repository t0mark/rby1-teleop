# 글러브 입력 이미지 (glove): vr 이미지 + Manus SDK + 손 리타게팅
# Manus SDK(Python)는 third_party/manus_sdk 에 두고 추가 빌드 컨텍스트로 받는다 (MANUS 배포 SDK, git 추적 안 함)

FROM t0mark251/vr

# libusb-1.0-0·libzmq5·libgomp1: libManusSDK 네이티브 런타임
RUN apt-get update && apt-get install -y --no-install-recommends \
    libusb-1.0-0 \
    libzmq5 \
    libgomp1 \
    && rm -rf /var/lib/apt/lists/*

# Manus SDK 바인딩 런타임(cffi)과 SDK 패키지 (Integrated 모드로 동글 직접 접속, 네이티브 바이너리 포함 폴더째 복사)
RUN pip install --no-cache-dir cffi
COPY --from=manus_sdk manus_sdk /opt/manus_sdk/manus_sdk
RUN cp -r /opt/manus_sdk/manus_sdk "$(python -c 'import site; print(site.getsitepackages()[0])')/" \
    && rm -rf /opt/manus_sdk

# 손 리타게팅 (glove_retarget/hand_retargeter.py)
# - torch(CPU): dex-retargeting 최적화 의존성 / six: dex-retargeting 내장 URDF 파서 의존성
RUN pip install --no-cache-dir "torch==2.15.0" --index-url https://download.pytorch.org/whl/cpu \
    && pip install --no-cache-dir \
    "dex_retargeting==0.5.0" \
    six
