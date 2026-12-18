#!/usr/bin/env bash
# Isolated runtime environment for PROOF training & evaluation.
# Usage:
#   source <PROOF_ROOT>/env.sh [GPU_INDEX]

_ENV_SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
if [[ -d "${_ENV_SCRIPT_DIR}/runtime" ]]; then
    export PROOF_ROOT="${PROOF_ROOT:-${_ENV_SCRIPT_DIR}}"
else
    export PROOF_ROOT="${PROOF_ROOT:-$(cd -- "${_ENV_SCRIPT_DIR}/../../.." && pwd -P)}"
fi
unset _ENV_SCRIPT_DIR

export VIRTUAL_ENV="${PROOF_ROOT}/runtime/.venv"
export PATH="${VIRTUAL_ENV}/bin:${HOME}/.local/bin:${PATH}"

# 1. Strict isolation from shared ~/.local and /tmp
export PYTHONNOUSERSITE=1
export TMPDIR="${PROOF_ROOT}/tmp"
export UV_CACHE_DIR="${PROOF_ROOT}/tmp/uv_cache"
export XDG_CACHE_HOME="${PROOF_ROOT}/tmp/xdg_cache"
export HF_HOME="${PROOF_ROOT}/tmp/hf_cache"
export WARP_CACHE_PATH="${PROOF_ROOT}/tmp/warp_cache"
export TRITON_CACHE_DIR="${PROOF_ROOT}/tmp/triton_cache"
mkdir -p "${TMPDIR}" "${UV_CACHE_DIR}" "${XDG_CACHE_HOME}" \
    "${HF_HOME}" "${WARP_CACHE_PATH}" "${TRITON_CACHE_DIR}"

# 2. Headless defaults & CPU thread cap for high-core servers
export OMNI_KIT_ACCEPT_EULA=YES
export ACCEPT_EULA=Y
export PRIVACY_CONSENT=Y
export PYTHONUNBUFFERED=1
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-4}"
export MKL_NUM_THREADS="${MKL_NUM_THREADS:-4}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-4}"

# 3. Prioritize venv CUDA/cuDNN/torch libs + PROOF dynamic-batch CNN fix
if [[ -x "${VIRTUAL_ENV}/bin/python" ]]; then
    CURRENT_PY_ENV_SITE="$("${VIRTUAL_ENV}/bin/python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
    _extra_ld=""
    for _d in \
        "${CURRENT_PY_ENV_SITE}/nvidia/cudnn/lib" \
        "${CURRENT_PY_ENV_SITE}/nvidia/cuda_runtime/lib" \
        "${CURRENT_PY_ENV_SITE}/nvidia/cu12/lib" \
        "${CURRENT_PY_ENV_SITE}/nvidia/cu13/lib" \
        "${CURRENT_PY_ENV_SITE}/torch/lib"; do
        if [[ -d "${_d}" ]]; then
            _extra_ld="${_extra_ld:+${_extra_ld}:}${_d}"
        fi
    done
    if [[ -n "${_extra_ld}" ]]; then
        export LD_LIBRARY_PATH="${_extra_ld}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
    fi
fi
export TORCH_CUDNN_V8_API_DISABLED=1

# 4. Bind physical GPU index to immutable UUID if provided
if [[ -n "${1:-}" ]]; then
    export CUDA_DEVICE_ORDER=PCI_BUS_ID
    export CUDA_VISIBLE_DEVICES="$(nvidia-smi -i "$1" --query-gpu=uuid --format=csv,noheader)"
fi
