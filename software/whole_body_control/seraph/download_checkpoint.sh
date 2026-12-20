#!/usr/bin/env bash
# Seraph(Aurora)에서 학습 완료된 Maknae 미니 냉장고 RL 정책(.pt, RPi5 .npz, 영상, TensorBoard) 다운로드.

set -euo pipefail

WBC_DIR="$(cd "$(dirname "$0")/.." && pwd)"
HOST="${SERAPH_HOST:?Set SERAPH_HOST to your Slurm cluster hostname}"
PORT="${SERAPH_PORT:-22}"
USER_NAME="${SERAPH_USER:-${USER}}"
REMOTE_OUT="${REMOTE_OUT:-/data/${USER_NAME}/outputs/maknae-fridge-ppo}"
LOCAL_OUT="${1:-${WBC_DIR}/outputs/fridge_ppo}"

CTL_SOCK="/tmp/seraph-wbc-dl-${USER_NAME}-$$"
SSH_OPTS=(-p "${PORT}" -o ControlPath="${CTL_SOCK}" -o ControlMaster=auto -o ControlPersist=10m -o ServerAliveInterval=30)
SCP_OPTS=(-P "${PORT}" -o ControlPath="${CTL_SOCK}" -o ControlMaster=auto)

cleanup() {
    ssh -p "${PORT}" -o ControlPath="${CTL_SOCK}" -O exit "${USER_NAME}@${HOST}" >/dev/null 2>&1 || true
    rm -f "${CTL_SOCK}"
}
trap cleanup EXIT

mkdir -p "${LOCAL_OUT}/videos"
echo "🔐 Seraph 비밀번호를 1번만 입력해 주세요..."
ssh "${SSH_OPTS[@]}" "${USER_NAME}@${HOST}" "ls -lh '${REMOTE_OUT}'"

echo "⬇️  best_policy.pt / latest_policy.pt / ckpt_level_*.pt / actor_deploy.npz 다운로드 중..."
scp "${SCP_OPTS[@]}" "${USER_NAME}@${HOST}:${REMOTE_OUT}/best_policy.pt" "${LOCAL_OUT}/" 2>/dev/null || true
scp "${SCP_OPTS[@]}" "${USER_NAME}@${HOST}:${REMOTE_OUT}/latest_policy.pt" "${LOCAL_OUT}/" 2>/dev/null || true
scp "${SCP_OPTS[@]}" "${USER_NAME}@${HOST}:${REMOTE_OUT}/ckpt_level_*.pt" "${LOCAL_OUT}/" 2>/dev/null || true
scp "${SCP_OPTS[@]}" "${USER_NAME}@${HOST}:${REMOTE_OUT}/actor_deploy.npz" "${LOCAL_OUT}/" 2>/dev/null || true
scp "${SCP_OPTS[@]}" -r "${USER_NAME}@${HOST}:${REMOTE_OUT}/videos/." "${LOCAL_OUT}/videos/" 2>/dev/null || true

echo
echo "✅ 다운로드 완료: ${LOCAL_OUT}"
echo "로컬 평가 및 영상 녹화:"
echo "  ~/.venvs/mujoco-studio/bin/python ${WBC_DIR}/scripts/eval_fridge_policy.py ${LOCAL_OUT}/best_policy.pt --video-dir /tmp/fridge_eval"
