#!/usr/bin/env bash
# KHU Seraph (Aurora)에 Maknae 전신 제어 코드+3D 모델 업로드 및 미니 냉장고 RL Slurm 잡 제출.
# - 마스터 노드에서는 디렉토리 생성 및 sbatch 제출만 수행(SERAPH 규정 준수).
# - SSH ControlMaster로 비밀번호는 딱 1회만 입력합니다.

set -euo pipefail

WBC_DIR="$(cd "$(dirname "$0")/.." && pwd)"
REPO_ROOT="$(cd "${WBC_DIR}/../.." && pwd)"

HOST="${SERAPH_HOST:?Set SERAPH_HOST to your Slurm cluster hostname}"
PORT="${SERAPH_PORT:-22}"
USER_NAME="${SERAPH_USER:-${USER}}"
REMOTE_DIR="/data/${USER_NAME}/maknae_wbc"
REMOTE_BUNDLE="${REMOTE_DIR}/maknae_wbc_bundle.tar.gz"
REMOTE_SBATCH="${REMOTE_DIR}/train_fridge_ppo.sbatch"
LOCAL_SBATCH="${WBC_DIR}/seraph/train_fridge_ppo.sbatch"

TOTAL_STEPS="${TOTAL_STEPS:-25000000}"
NUM_WORKERS="${NUM_WORKERS:-8}"
ENVS_PER_WORKER="${ENVS_PER_WORKER:-4}"
EVAL_INTERVAL="${EVAL_INTERVAL:-100}"
RECORD_VIDEO="${RECORD_VIDEO:-0}"
SEED="${SEED:-42}"
FRIDGE_FREE="${FRIDGE_FREE:-0}"
FRESH_START="${FRESH_START:-0}"
WANDB_PROJECT="${WANDB_PROJECT:-maknae-fridge-wbc}"

TMP_BUNDLE="$(mktemp /tmp/maknae_wbc_bundle_XXXXXX.tar.gz)"
CTL_SOCK="/tmp/seraph-wbc-cm-${USER_NAME}-$$"
SSH_OPTS=(-p "${PORT}" -o ControlPath="${CTL_SOCK}" -o ControlMaster=auto -o ControlPersist=10m -o ServerAliveInterval=30)
SCP_OPTS=(-P "${PORT}" -o ControlPath="${CTL_SOCK}" -o ControlMaster=auto)

cleanup() {
    ssh -p "${PORT}" -o ControlPath="${CTL_SOCK}" -O exit "${USER_NAME}@${HOST}" >/dev/null 2>&1 || true
    rm -f "${CTL_SOCK}" "${TMP_BUNDLE}"
}
trap cleanup EXIT

echo "================================================================"
echo "  Maknae Whole-Body Mini-Fridge RL -> KHU Seraph (Aurora)"
echo "  접속: ${USER_NAME}@${HOST}:${PORT}"
echo "  학습: TOTAL_STEPS=${TOTAL_STEPS}, WORKERS=${NUM_WORKERS}x${ENVS_PER_WORKER}, EVAL_INTERVAL=${EVAL_INTERVAL}, VIDEO=${RECORD_VIDEO}, FRESH=${FRESH_START}"
echo "================================================================"

if [[ -z "${WANDB_API_KEY:-}" && -r "${HOME}/.netrc" ]]; then
    WANDB_API_KEY="$(python3 -c "import netrc, os; n=netrc.netrc(os.path.expanduser('~/.netrc')); a=next((n.authenticators(h) for h in ('api.forge.coreweave.com','api.wandb.ai') if n.authenticators(h)), None); print(a[2] if a and a[2] else '', end='')" 2>/dev/null || true)"
    if [[ -n "${WANDB_API_KEY:-}" ]]; then
        echo "-> ~/.netrc 에 저장된 W&B 자격 증명을 자동 사용합니다."
    fi
fi
if [[ -z "${WANDB_API_KEY:-}" ]]; then
    echo
    read -r -s -p "W&B API Key (실시간 외부 모니터링용, 안 쓰려면 Enter): " WANDB_API_KEY
    echo
fi
if [[ -n "${WANDB_API_KEY:-}" ]]; then
    WANDB_ENABLE=1
    WANDB_MODE=online
    echo "-> W&B online 모니터링 활성화 (project: ${WANDB_PROJECT}, 영상은 학습 후 오프라인 고화질 생성)"
else
    WANDB_ENABLE=0
    WANDB_MODE=offline
    echo "-> W&B 비활성화 (TensorBoard 로컬 로그만 기록)"
fi

echo
echo "📦 코드 및 조립 모델 패키징 중..."
tar -czf "${TMP_BUNDLE}" \
    -C "${REPO_ROOT}" \
    --exclude='__pycache__' \
    --exclude='*.pyc' \
    --exclude='.pytest_cache' \
    --exclude='software/whole_body_control/outputs' \
    --exclude='hardware/mobile_base/models/cad' \
    --exclude='hardware/mobile_base/models/images' \
    --exclude='hardware/mobile_base/models/sim/*.glb' \
    --exclude='hardware/mobile_base/models/sim/*.usda' \
    --exclude='hardware/mobile_base/models/sim/*.usdc' \
    software/whole_body_control \
    hardware/mobile_base/models/sim/mobile_robot.xml \
    hardware/mobile_base/models/meshes

echo "   번들 크기: $(du -h "${TMP_BUNDLE}" | awk '{print $1}')"

echo
echo "🔐 Seraph 비밀번호를 1번만 입력해 주세요..."
ssh "${SSH_OPTS[@]}" "${USER_NAME}@${HOST}" "mkdir -p '${REMOTE_DIR}' '/data/${USER_NAME}/logs' '/data/${USER_NAME}/outputs'"

# 기존 동일 이름 잡이 돌고 있으면 충돌 방지를 위해 취소 여부 확인 후 정리
EXISTING_JOBS=$(ssh "${SSH_OPTS[@]}" "${USER_NAME}@${HOST}" "squeue -u '${USER_NAME}' -n maknae-fridge-ppo -h -o '%i' | tr '\n' ' '")
if [[ -n "${EXISTING_JOBS// /}" ]]; then
    echo "⚠️  이미 실행/대기 중인 maknae-fridge-ppo 잡이 있습니다: ${EXISTING_JOBS}"
    if [[ "${FRESH_START}" == "1" ]]; then
        echo "   기존 잡을 scancel 하고 이전 체크포인트를 아카이브한 뒤 처음부터(FRESH_START=1) 재시작합니다..."
    else
        echo "   기존 잡을 scancel 하고 체크포인트(latest_policy.pt)에서 이어서 재시작합니다..."
    fi
    ssh "${SSH_OPTS[@]}" "${USER_NAME}@${HOST}" "scancel ${EXISTING_JOBS}"
    sleep 2
fi

echo "⬆️  번들 및 sbatch 업로드 중..."
scp "${SCP_OPTS[@]}" "${TMP_BUNDLE}" "${USER_NAME}@${HOST}:${REMOTE_BUNDLE}"
scp "${SCP_OPTS[@]}" "${LOCAL_SBATCH}" "${USER_NAME}@${HOST}:${REMOTE_SBATCH}"

echo "🚀 Slurm 잡 제출 중..."
COMMON_ENV="BUNDLE_ARCHIVE='${REMOTE_BUNDLE}' TOTAL_STEPS='${TOTAL_STEPS}' NUM_WORKERS='${NUM_WORKERS}' ENVS_PER_WORKER='${ENVS_PER_WORKER}' EVAL_INTERVAL='${EVAL_INTERVAL}' RECORD_VIDEO='${RECORD_VIDEO}' SEED='${SEED}' FRIDGE_FREE='${FRIDGE_FREE}' FRESH_START='${FRESH_START}'"
if [[ "${WANDB_ENABLE}" == "1" ]]; then
    SUBMIT_OUT=$(ssh "${SSH_OPTS[@]}" "${USER_NAME}@${HOST}" \
        "${COMMON_ENV} WANDB_ENABLE=1 WANDB_MODE=online WANDB_PROJECT='${WANDB_PROJECT}' WANDB_API_KEY='${WANDB_API_KEY}' sbatch '${REMOTE_SBATCH}'")
else
    SUBMIT_OUT=$(ssh "${SSH_OPTS[@]}" "${USER_NAME}@${HOST}" \
        "${COMMON_ENV} WANDB_ENABLE=0 WANDB_MODE=offline sbatch '${REMOTE_SBATCH}'")
fi
echo "   ${SUBMIT_OUT}"
JOB_ID=$(echo "${SUBMIT_OUT}" | grep -o '[0-9]\+' | tail -n 1 || true)

echo
echo "📊 현재 큐 상태:"
ssh "${SSH_OPTS[@]}" "${USER_NAME}@${HOST}" "squeue -u '${USER_NAME}'"

if [[ -n "${JOB_ID:-}" ]]; then
    LOG_PATH="/data/${USER_NAME}/logs/maknae-fridge-ppo-${JOB_ID}.out"
    echo
    echo "⏳ 초기 시작 로그 확인 중 (최대 25초 대기)..."
    for _ in $(seq 1 5); do
        if ssh "${SSH_OPTS[@]}" "${USER_NAME}@${HOST}" "test -s '${LOG_PATH}'" 2>/dev/null; then
            sleep 3
            ssh "${SSH_OPTS[@]}" "${USER_NAME}@${HOST}" "head -n 30 '${LOG_PATH}'"
            break
        fi
        sleep 5
    done
fi

echo
echo "================================================================"
echo "  제출 완료! Job ID: ${JOB_ID:-확인필요}"
echo "  로그 확인: ssh -p ${PORT} ${USER_NAME}@${HOST} 'tail -f /data/${USER_NAME}/logs/maknae-fridge-ppo-${JOB_ID}.out'"
echo "  체크포인트 다운로드: ${WBC_DIR}/seraph/download_checkpoint.sh"
echo "================================================================"
