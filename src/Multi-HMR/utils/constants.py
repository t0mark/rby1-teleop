# Multi-HMR
# Copyright (c) 2024-present NAVER Corp.
# CC BY-NC-SA 4.0 license

import os

# 모델 파일 폴더 (환경변수 MULTIHMR_MODEL_DIR, 없으면 상대경로 models)
MODEL_DIR = os.environ.get('MULTIHMR_MODEL_DIR', 'models')
SMPLX_DIR = MODEL_DIR
MEAN_PARAMS = os.path.join(MODEL_DIR, 'smpl_mean_params.npz')
CACHE_DIR_MULTIHMR = os.path.join(MODEL_DIR, 'multiHMR')

ANNOT_DIR = 'data'
BEDLAM_DIR = 'data/BEDLAM'
EHF_DIR = 'data/EHF'
THREEDPW_DIR = 'data/3DPW'

SMPLX2SMPL_REGRESSOR = os.path.join(MODEL_DIR, 'smplx/smplx2smpl.pkl')