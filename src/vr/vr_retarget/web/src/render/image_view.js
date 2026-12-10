// 카메라 영상 스크린: 로봇 머리 카메라의 JPEG 프레임을 카메라 시야에 맞춘 평면에 띄운다. VR·데스크톱 공용.
//
// - 배치: camera_screen 메시지의 꼭짓점 4개(좌상·우상·우하·좌하, 카메라 앵커 로컬, WebXR 기저)를
//   z-거울(x, y, -z)로 바꿔 RobotView의 카메라 앵커 노드 아래에 둔다. 로봇 머리를 따라 움직인다.
// - 영상: image 채널 JPEG → createImageBitmap 디코드 → DynamicTexture 갱신. 디코드 중에 온 프레임은 버린다.
// - 머티리얼: 조명 무시(자체 발광), 양면 표시.
// - 카메라 앵커가 아직 없으면(로봇 구성 로드 전) 프레임·메시지를 받을 때마다 다시 배치를 시도한다.

// 수신률 갱신 주기(ms)
const RX_RATE_INTERVAL_MS = 1000;

export class ImageView {
    /**
     * 스크린 상태와 수신 통계를 초기화한다. scene: Babylon 씬. robotView: 카메라 앵커를 제공하는 RobotView.
     */
    constructor(scene, robotView) {
        this._scene = scene;
        this._robotView = robotView;

        // 마지막 스크린 배치 메시지와 그것으로 만든 스크린 메시·텍스처·머티리얼
        this._screenInfo = null;
        this._screenMesh = null;
        this._texture = null;
        this._material = null;

        // JPEG 디코드 진행 여부 (진행 중에 온 프레임은 버린다)
        this._decoding = false;

        // 수신·표시 통계 (HUD 표시용, 차이가 버린 프레임)
        this._rxHz = 0;
        this._shownHz = 0;
        this._rxCount = 0;
        this._shownCount = 0;
        setInterval(() => this._updateRates(), RX_RATE_INTERVAL_MS);
    }

    /** 최근 1초 프레임 수신률(Hz). */
    get rxHz() {
        return this._rxHz;
    }

    /** 최근 1초 프레임 표시율(Hz). */
    get shownHz() {
        return this._shownHz;
    }

    /** 스크린 배치 여부. */
    get hasScreen() {
        return this._screenMesh !== null;
    }

    /**
     * camera_screen 메시지로 스크린을 (다시) 배치한다. 반환값 없음.
     * msg: {width, height, corners[4][3]} — 해상도와 꼭짓점(좌상·우상·우하·좌하, 카메라 앵커 로컬, WebXR 기저).
     */
    applyScreen(msg) {
        this._screenInfo = msg;
        this._disposeScreen();
        this._tryBuildScreen();
    }

    /**
     * image 채널 JPEG 프레임을 디코드해 스크린 텍스처에 그린다 (디코드 중이면 버림). 반환값 없음.
     */
    apply(jpegBuffer) {
        this._rxCount += 1;

        // 스크린이 없으면 배치를 다시 시도하고, 그래도 없으면 버린다
        if (this._screenMesh === null) this._tryBuildScreen();
        if (this._screenMesh === null || this._decoding) return;

        // 비동기 디코드 후 텍스처 갱신
        this._decoding = true;
        createImageBitmap(new Blob([jpegBuffer], { type: "image/jpeg" }))
            .then((bitmap) => this._drawFrame(bitmap))
            .catch((e) => console.warn("[image] JPEG 디코드 실패:", e))
            .finally(() => { this._decoding = false; });
    }

    /**
     * 디코드된 프레임을 텍스처에 그린다 (스크린이 그 사이 사라졌으면 버림). 반환값 없음.
     */
    _drawFrame(bitmap) {
        if (this._texture !== null) {
            const size = this._texture.getSize();
            this._texture.getContext().drawImage(bitmap, 0, 0, size.width, size.height);
            this._texture.update();
            this._shownCount += 1;
        }
        bitmap.close();
    }

    /**
     * 배치 메시지와 카메라 앵커가 모두 있으면 스크린 메시·텍스처를 만든다 (이미 있으면 무시). 반환값 없음.
     */
    _tryBuildScreen() {
        const anchor = this._robotView.cameraAnchorNode();
        if (this._screenInfo === null || anchor === null || this._screenMesh !== null) return;
        const { width, height, corners } = this._screenInfo;

        // 꼭짓점: WebXR 기저 → 왼손 씬 표시 (z-거울)
        const positions = [];
        for (const corner of corners) positions.push(corner[0], corner[1], -corner[2]);

        // 텍스처 좌표: 캔버스 윗줄이 v=1 (DynamicTexture 기본 invertY)
        const uvs = [0, 1, 1, 1, 1, 0, 0, 0];
        const indices = [0, 1, 2, 0, 2, 3];

        // 스크린 메시 생성 후 카메라 앵커 아래에 배치
        const mesh = new BABYLON.Mesh("cameraScreen", this._scene);
        const vertexData = new BABYLON.VertexData();
        vertexData.positions = positions;
        vertexData.uvs = uvs;
        vertexData.indices = indices;
        vertexData.applyToMesh(mesh, false);
        mesh.parent = anchor;
        mesh.isPickable = false;

        // 영상 텍스처와 자체 발광 머티리얼 (양면)
        const texture = new BABYLON.DynamicTexture("cameraScreenTex", { width, height }, this._scene, false);
        const material = new BABYLON.StandardMaterial("cameraScreenMat", this._scene);
        material.emissiveTexture = texture;
        material.disableLighting = true;
        material.backFaceCulling = false;
        mesh.material = material;

        this._screenMesh = mesh;
        this._texture = texture;
        this._material = material;
        console.log(`[image] 카메라 스크린 배치: ${width}x${height}`);
    }

    /**
     * 스크린 메시·텍스처·머티리얼을 폐기한다 (없으면 무시). 반환값 없음.
     */
    _disposeScreen() {
        if (this._screenMesh !== null) this._screenMesh.dispose();
        if (this._material !== null) this._material.dispose();
        if (this._texture !== null) this._texture.dispose();
        this._screenMesh = null;
        this._material = null;
        this._texture = null;
    }

    /**
     * 최근 주기 수신·표시 횟수로 수신률·표시율을 갱신한다. 반환값 없음.
     */
    _updateRates() {
        this._rxHz = this._rxCount;
        this._shownHz = this._shownCount;
        this._rxCount = 0;
        this._shownCount = 0;
    }
}
