#!/usr/bin/env bash
# =============================================================================
# Detached tmux job launcher for PROOF training and evaluation.
#
# Usage:
#   bash scripts/ops/launch_job.sh <JOB_NAME> <GPU_INDEX> -- <COMMAND...>
#
# Creates <PROOF_ROOT>/logs/jobs/<JOB_NAME>/ with:
#   console.log, argv.sh, gpu_uuid, gpu_index, source_commit, pre_gpu.csv, exit_code
# =============================================================================
set -euo pipefail

if [[ $# -lt 4 ]]; then
    echo "Usage: bash $0 <JOB_NAME> <GPU_INDEX> -- <COMMAND...>" >&2
    exit 2
fi

JOB_NAME="$1"
GPU_IDX="$2"
shift 2
if [[ "$1" != "--" ]]; then
    echo "Expected '--' before command." >&2
    exit 2
fi
shift

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
REPO_DIR="$(cd -- "${SCRIPT_DIR}/../.." && pwd -P)"
PROOF_ROOT="${PROOF_ROOT:-$(cd -- "${REPO_DIR}/.." && pwd -P)}"
SESSION_NAME="proof_${JOB_NAME}"
JOB_DIR="${PROOF_ROOT}/logs/jobs/${JOB_NAME}"

if [[ ! -x "${PROOF_ROOT}/runtime/.venv/bin/python" ]]; then
    echo "[ERROR] Missing runtime environment at ${PROOF_ROOT}/runtime/.venv" >&2
    exit 2
fi

if tmux has-session -t "=${SESSION_NAME}" 2>/dev/null; then
    echo "[ERROR] tmux session '${SESSION_NAME}' already exists." >&2
    exit 2
fi

GPU_UUID="$(nvidia-smi -i "${GPU_IDX}" --query-gpu=uuid --format=csv,noheader)"
if [[ "${GPU_UUID}" != GPU-* ]]; then
    echo "[ERROR] Failed to resolve GPU UUID for physical GPU ${GPU_IDX}" >&2
    exit 2
fi

mkdir -p "${JOB_DIR}"
printf '%s\n' "${GPU_UUID}" > "${JOB_DIR}/gpu_uuid"
printf '%s\n' "${GPU_IDX}" > "${JOB_DIR}/gpu_index"
git -C "${REPO_DIR}" rev-parse HEAD > "${JOB_DIR}/source_commit"
nvidia-smi --query-gpu=index,memory.used,memory.free,utilization.gpu --format=csv > "${JOB_DIR}/pre_gpu.csv"

CMD_Q=""
for arg in "$@"; do
    CMD_Q+=" $(printf '%q' "$arg")"
done
printf '%s\n' "${CMD_Q# }" > "${JOB_DIR}/argv.sh"

RUNNER_SH="${JOB_DIR}/run_inside_tmux.sh"
cat > "${RUNNER_SH}" <<EOF
#!/usr/bin/env bash
set -eo pipefail
source '${PROOF_ROOT}/env.sh' '${GPU_IDX}'
cd '${REPO_DIR}'
exec > >(tee -a '${JOB_DIR}/console.log') 2>&1
trap 'rc=\$?; printf "%s\n" "\$rc" > "${JOB_DIR}/exit_code"; echo "[EXIT] rc=\$rc at \$(date -Iseconds)"' EXIT
echo "[START] \$(date -Iseconds) | job=${JOB_NAME} | commit=\$(git rev-parse --short HEAD) | GPU=${GPU_IDX} (${GPU_UUID})"
${CMD_Q# }
EOF
chmod +x "${RUNNER_SH}"

tmux new-session -d -s "${SESSION_NAME}" -c "${REPO_DIR}" "bash '${RUNNER_SH}'"
echo "[LAUNCHED] session=${SESSION_NAME} gpu=${GPU_IDX} (${GPU_UUID}) log=${JOB_DIR}/console.log"
