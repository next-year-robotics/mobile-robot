#!/usr/bin/bash
#SBATCH --job-name=maknae-fridge-ppo
#SBATCH --gres=gpu:1
#SBATCH --cpus-per-gpu=8
#SBATCH --mem-per-gpu=32G
#SBATCH --partition=batch_ugrad
#SBATCH --time=1-00:00:00
#SBATCH --output=/data/%u/logs/maknae-fridge-ppo-%j.out

# KHU Seraph (Aurora) Maknae 전신 제어 미니 냉장고 열기 Asymmetric PPO 학습 스크립트.
# - SERAPH 규정 준수: 압축 해제·환경 설치·학습은 전부 계산 노드(/local_datasets)에서만 수행.
# - 기존 lerobot conda 환경의 CUDA PyTorch를 재사용하는 경량 venv(/data/$USER/venvs/maknae-wbc)를
#   최초 1회 자동 생성하고 mujoco/gymnasium/osqp 등만 추가 설치합니다.

set -euo pipefail

USER_NAME=${USER:?USER must be set}
BUNDLE_ARCHIVE=${BUNDLE_ARCHIVE:-/data/${USER_NAME}/maknae_wbc/maknae_wbc_bundle.tar.gz}
LOCAL_JOB_ROOT=/local_datasets/${USER_NAME}/maknae-wbc-${SLURM_JOB_ID}
OUTPUT_DIR=${OUTPUT_DIR:-/data/${USER_NAME}/outputs/maknae-fridge-ppo}
CONDA_ROOT=${CONDA_ROOT:-/data/${USER_NAME}/anaconda3}
BASE_CONDA_ENV=${BASE_CONDA_ENV:-lerobot}
VENV_DIR=${VENV_DIR:-/data/${USER_NAME}/venvs/maknae-wbc}

TOTAL_STEPS=${TOTAL_STEPS:-25000000}
NUM_WORKERS=${NUM_WORKERS:-8}
ENVS_PER_WORKER=${ENVS_PER_WORKER:-4}
ROLLOUT_STEPS=${ROLLOUT_STEPS:-256}
EVAL_INTERVAL=${EVAL_INTERVAL:-100}
RECORD_VIDEO=${RECORD_VIDEO:-0}
SEED=${SEED:-42}
WANDB_ENABLE=${WANDB_ENABLE:-0}
WANDB_MODE=${WANDB_MODE:-offline}
FRIDGE_FREE=${FRIDGE_FREE:-0}
FRESH_START=${FRESH_START:-0}

cleanup_local_data() {
    rm -rf -- "${LOCAL_JOB_ROOT:?}"
}
trap cleanup_local_data EXIT

if [[ ! -r "${BUNDLE_ARCHIVE}" ]]; then
    echo "Bundle archive is missing or unreadable: ${BUNDLE_ARCHIVE}" >&2
    exit 1
fi

if [[ "${FRESH_START}" == "1" && -d "${OUTPUT_DIR}" ]] && [[ -n "$(ls -A "${OUTPUT_DIR}" 2>/dev/null || true)" ]]; then
    ARCHIVE_DIR="${OUTPUT_DIR}_archive_$(date +%Y%m%d_%H%M%S)"
    echo "[fresh] Archiving previous checkpoints to ${ARCHIVE_DIR}"
    mv "${OUTPUT_DIR}" "${ARCHIVE_DIR}"
fi

mkdir -p \
    "${LOCAL_JOB_ROOT}" \
    "${OUTPUT_DIR}" \
    "/data/${USER_NAME}/logs" \
    "/data/${USER_NAME}/venvs" \
    "/data/${USER_NAME}/cache/pip" \
    "/data/${USER_NAME}/cache/torch"

export PIP_CACHE_DIR=/data/${USER_NAME}/cache/pip
export TORCH_HOME=/data/${USER_NAME}/cache/torch
export TMPDIR=${LOCAL_JOB_ROOT}/tmp
export MUJOCO_GL=egl
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
mkdir -p "${TMPDIR}"

# 1) 계산 노드 로컬 디스크에 코드+모델 아카이브 해제
cp "${BUNDLE_ARCHIVE}" "${LOCAL_JOB_ROOT}/"
tar -xzf "${LOCAL_JOB_ROOT}/$(basename "${BUNDLE_ARCHIVE}")" -C "${LOCAL_JOB_ROOT}"

WBC_DIR="${LOCAL_JOB_ROOT}/software/whole_body_control"
if [[ ! -r "${WBC_DIR}/pyproject.toml" ]]; then
    echo "Invalid bundle layout: ${WBC_DIR}/pyproject.toml not found" >&2
    exit 1
fi

# 2) 기존 conda 환경(lerobot의 CUDA PyTorch)을 상속하는 경량 venv 준비
source "${CONDA_ROOT}/etc/profile.d/conda.sh"
conda activate "${BASE_CONDA_ENV}"

if [[ ! -x "${VENV_DIR}/bin/python" ]]; then
    echo "[setup] Creating venv inheriting CUDA PyTorch from conda env '${BASE_CONDA_ENV}': ${VENV_DIR}"
    python -m venv --system-site-packages "${VENV_DIR}"
fi

PY="${VENV_DIR}/bin/python"
PIP="${VENV_DIR}/bin/pip"

# 필요한 경량 패키지 설치 (최초 1회만 다운로드, 이후 캐시/기설치 사용)
"${PY}" -c "import mujoco, gymnasium, osqp, scipy, yaml, imageio, tensorboard" 2>/dev/null || \
    "${PIP}" install --upgrade "mujoco>=3.2" gymnasium osqp scipy pyyaml imageio imageio-ffmpeg tensorboard

# 현재 잡의 최신 maknae-wbc 소스를 경로로 연결 (다른 잡과 venv 충돌 방지 위해 PYTHONPATH 우선)
export PYTHONPATH="${WBC_DIR}/src:${PYTHONPATH:-}"

echo "================================================================"
echo "  Maknae Whole-Body Mini-Fridge Asymmetric PPO (Seraph)"
echo "  job_id=${SLURM_JOB_ID} host=$(hostname)"
echo "  output_dir=${OUTPUT_DIR}"
echo "  total_steps=${TOTAL_STEPS} workers=${NUM_WORKERS}x${ENVS_PER_WORKER} eval_interval=${EVAL_INTERVAL} record_video=${RECORD_VIDEO} seed=${SEED}"
echo "================================================================"
"${PY}" -c "import torch, mujoco, gymnasium; print('python:', __import__('sys').version.split()[0], '| torch:', torch.__version__, 'cuda:', torch.cuda.is_available(), '| mujoco:', mujoco.__version__, '| gym:', gymnasium.__version__)"
nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader

EXTRA_ARGS=()
if [[ "${FRESH_START}" != "1" && -r "${OUTPUT_DIR}/latest_policy.pt" ]]; then
    echo "[resume] Found existing checkpoint: ${OUTPUT_DIR}/latest_policy.pt"
    EXTRA_ARGS+=(--resume "${OUTPUT_DIR}/latest_policy.pt")
fi
if [[ "${WANDB_ENABLE}" == "1" ]]; then
    "${PY}" -c "import wandb" 2>/dev/null || "${PIP}" install wandb
    export WANDB_MODE
    EXTRA_ARGS+=(--wandb --wandb-project "${WANDB_PROJECT:-maknae-fridge-wbc}")
fi
if [[ "${FRIDGE_FREE}" == "1" ]]; then
    EXTRA_ARGS+=(--fridge-free)
fi
if [[ "${RECORD_VIDEO}" == "1" ]]; then
    EXTRA_ARGS+=(--record-video)
fi

"${PY}" "${WBC_DIR}/scripts/train_fridge_ppo.py" \
    --total-steps "${TOTAL_STEPS}" \
    --num-workers "${NUM_WORKERS}" \
    --envs-per-worker "${ENVS_PER_WORKER}" \
    --rollout-steps "${ROLLOUT_STEPS}" \
    --eval-interval "${EVAL_INTERVAL}" \
    --seed "${SEED}" \
    --device cuda \
    --out-dir "${OUTPUT_DIR}" \
    "${EXTRA_ARGS[@]}"

echo "================================================================"
echo "  Training completed: ${OUTPUT_DIR}"
echo "  Deployable RPi5 actor: ${OUTPUT_DIR}/actor_deploy.npz"
echo "================================================================"
