#!/usr/bin/env bash
# =============================================================================
# One-shot isolated environment installer for PROOF (IsaacLab 3.0 + LocoLab + Z_RL).
# Automatically aligns PyTorch CUDA wheels (cu128 vs cu130) to the host GPU driver.
#
# Expected layout:
#   <PROOF_ROOT>/repo/     (this repository)
#   <PROOF_ROOT>/runtime/  (IsaacLab, LocoLab, z_rl, .venv)
#   <PROOF_ROOT>/logs/
#   <PROOF_ROOT>/tmp/
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
REPO_DIR="$(cd -- "${SCRIPT_DIR}/../.." && pwd -P)"
export PROOF_ROOT="${PROOF_ROOT:-$(cd -- "${REPO_DIR}/.." && pwd -P)}"
export RUNTIME_DIR="${PROOF_ROOT}/runtime"
export PATH="${HOME}/.local/bin:${PATH}"

export PYTHONNOUSERSITE=1
export TMPDIR="${PROOF_ROOT}/tmp"
export UV_CACHE_DIR="${PROOF_ROOT}/tmp/uv_cache"
export XDG_CACHE_HOME="${PROOF_ROOT}/tmp/xdg_cache"
export HF_HOME="${PROOF_ROOT}/tmp/hf_cache"
export WARP_CACHE_PATH="${PROOF_ROOT}/tmp/warp_cache"
export TRITON_CACHE_DIR="${PROOF_ROOT}/tmp/triton_cache"
export UV_LINK_MODE=copy

mkdir -p "${PROOF_ROOT}" "${RUNTIME_DIR}" "${PROOF_ROOT}/logs/jobs" \
    "${TMPDIR}" "${UV_CACHE_DIR}" "${XDG_CACHE_HOME}" \
    "${HF_HOME}" "${WARP_CACHE_PATH}" "${TRITON_CACHE_DIR}"

echo "[1/7] Checking IsaacLab 3.0, LocoLab, and z_rl in ${RUNTIME_DIR}..."
if [[ ! -d "${RUNTIME_DIR}/IsaacLab/.git" ]]; then
    git clone --branch main --depth 1 https://github.com/isaac-sim/IsaacLab.git "${RUNTIME_DIR}/IsaacLab"
else
    echo "  IsaacLab already present: $(git -C "${RUNTIME_DIR}/IsaacLab" rev-parse --short HEAD)"
fi

if [[ ! -d "${RUNTIME_DIR}/LocoLab/.git" ]]; then
    git clone https://github.com/syw-robotics/LocoLab.git "${RUNTIME_DIR}/LocoLab"
else
    echo "  LocoLab already present: $(git -C "${RUNTIME_DIR}/LocoLab" rev-parse --short HEAD)"
fi

if [[ ! -d "${RUNTIME_DIR}/z_rl/.git" ]]; then
    git clone https://github.com/syw-robotics/z_rl.git "${RUNTIME_DIR}/z_rl"
else
    echo "  z_rl already present: $(git -C "${RUNTIME_DIR}/z_rl" rev-parse --short HEAD)"
fi

echo "[2/7] Creating isolated Python 3.12 virtual environment..."
if [[ ! -x "${RUNTIME_DIR}/.venv/bin/python" ]]; then
    uv venv --python 3.12 "${RUNTIME_DIR}/.venv"
fi

# shellcheck disable=SC1091
source "${RUNTIME_DIR}/.venv/bin/activate"
python --version

echo "[3/7] Installing IsaacLab 3.0 (ovphysx + viser) + LocoLab + Z_RL..."
bash "${RUNTIME_DIR}/LocoLab/install.sh" "${RUNTIME_DIR}/IsaacLab" "${RUNTIME_DIR}/z_rl"

echo "[4/7] Installing proof_parkour, z_rl_proof, and opencv-python-headless..."
uv pip install --python "${RUNTIME_DIR}/.venv/bin/python" --no-deps \
    -e "${REPO_DIR}/source/proof_parkour" \
    -e "${REPO_DIR}/source/z_rl_proof"
uv pip install --python "${RUNTIME_DIR}/.venv/bin/python" opencv-python-headless

echo "[5/7] Checking host NVIDIA driver vs PyTorch CUDA build..."
DRV_MAJOR="$(nvidia-smi --query-gpu=driver_version --format=csv,noheader | head -n 1 | cut -d. -f1 || echo 0)"
echo "  Detected NVIDIA driver major version: ${DRV_MAJOR}"
if [[ "${DRV_MAJOR}" -gt 0 && "${DRV_MAJOR}" -lt 580 ]]; then
    echo "  Driver < 580 (CUDA 12.x): switching torch/torchvision to cu128 and warp-lang to 1.20.1+cu12..."
    uv pip install --python "${RUNTIME_DIR}/.venv/bin/python" \
        --index-url https://download.pytorch.org/whl/cu128 \
        --extra-index-url https://pypi.org/simple \
        --index-strategy unsafe-best-match \
        "torch==2.11.0+cu128" "torchvision==0.26.0+cu128"
    uv pip install --python "${RUNTIME_DIR}/.venv/bin/python" \
        "https://github.com/NVIDIA/warp/releases/download/v1.20.1/warp_lang-1.20.1%2Bcu12-py3-none-manylinux_2_28_x86_64.whl"
else
    echo "  Driver >= 580: keeping lockfile cu130 PyTorch wheels."
fi

echo "[6/7] Patching /tmp/IsaacLab hardcodes and IsaacLab 3.1 isaaclab_physx->isaaclab_ov shim..."
python - "${RUNTIME_DIR}/IsaacLab" <<'PY'
import pathlib, sys
root = pathlib.Path(sys.argv[1])
patched = []
for p in root.rglob("*.py"):
    text = p.read_text(encoding="utf-8", errors="ignore")
    if '"/tmp/IsaacLab"' in text or "'/tmp/IsaacLab'" in text:
        new_text = text.replace('"/tmp/IsaacLab"', 'os.path.join(os.environ.get("TMPDIR", "/tmp"), "IsaacLab")')
        new_text = new_text.replace("'/tmp/IsaacLab'", 'os.path.join(os.environ.get("TMPDIR", "/tmp"), "IsaacLab")')
        if "import os" not in new_text:
            new_text = "import os\n" + new_text
        p.write_text(new_text, encoding="utf-8")
        patched.append(str(p))
print(f"Patched /tmp/IsaacLab in {len(patched)} files:", patched)

shim = root / "source/isaaclab_isaacsim/isaaclab_physx/__init__.py"
if shim.exists():
    txt = shim.read_text(encoding="utf-8")
    old = '        module = importlib.import_module("isaaclab_isaacsim" + spec.name[len("isaaclab_physx") :])'
    new = '''        suffix = spec.name[len("isaaclab_physx") :]
        try:
            module = importlib.import_module("isaaclab_isaacsim" + suffix)
        except ModuleNotFoundError:
            module = importlib.import_module("isaaclab_ov" + suffix)'''
    if old in txt:
        shim.write_text(txt.replace(old, new, 1), encoding="utf-8")
        print("Patched isaaclab_physx->isaaclab_ov compatibility shim.")

locolab_phys = root.parent / "LocoLab/source/locolab/locolab/utils/physics.py"
if locolab_phys.exists():
    txt = locolab_phys.read_text(encoding="utf-8")
    old_imp = "from isaaclab.physics import PhysxAutoCfg"
    if old_imp in txt and "except ImportError:" not in txt:
        txt = txt.replace(
            old_imp,
            "try:\n    from isaaclab.physics import PhysxAutoCfg\nexcept ImportError:\n    PhysxAutoCfg = None",
            1,
        )
    old_field = "    physx: PhysxAutoCfg = PhysxAutoCfg(isaacsim_physx=isaacsim_physx, ovphysx=ovphysx)"
    if old_field in txt:
        txt = txt.replace(
            old_field,
            "    physx: OvPhysxCfg = OvPhysxCfg(gpu_max_rigid_patch_count=2**16) if PhysxAutoCfg is None else PhysxAutoCfg(isaacsim_physx=isaacsim_physx, ovphysx=ovphysx)",
            1,
        )
    old_loop = "        for backend in (physics.isaacsim_physx, physics.ovphysx, physics.physx.isaacsim_physx, physics.physx.ovphysx):"
    if old_loop in txt:
        txt = txt.replace(
            old_loop,
            '        _backends = [physics.isaacsim_physx, physics.ovphysx, physics.physx]\n        if hasattr(physics.physx, "isaacsim_physx"):\n            _backends.extend([physics.physx.isaacsim_physx, physics.physx.ovphysx])\n        for backend in _backends:',
            1,
        )
    txt = txt.replace("            ls_parallel=True,\n", "")
    locolab_phys.write_text(txt, encoding="utf-8")
    print("Patched LocoLab physics.py for IsaacLab 3.1 compatibility.")

locolab_sensors = root.parent / "LocoLab/source/locolab/locolab/assets/sensors"
if locolab_sensors.exists():
    for p in locolab_sensors.rglob("*.py"):
        t = p.read_text(encoding="utf-8", errors="ignore")
        orig = t
        t = t.replace("def __new__(cls, cfg):", "def __new__(cls, cfg, *args, **kwargs):")
        t = t.replace("return sensor_class(cfg)", "return sensor_class(cfg, *args, **kwargs)")
        t = t.replace("return cls.resolve_class()(cfg)", "return cls.resolve_class()(cfg, *args, **kwargs)")
        t = t.replace(")(cfg)", ")(cfg, *args, **kwargs)")
        t = t.replace("def __init__(self, cfg: VolumePointsCfg):", "def __init__(self, cfg: VolumePointsCfg, *args, **kwargs):")
        t = t.replace("super().__init__(cfg)", "super().__init__(cfg, *args, **kwargs)")
        if t != orig:
            p.write_text(t, encoding="utf-8")
            print("Patched sensor signature:", p.name)
PY

echo "[7/7] Installing env.sh and running CPU-only import verification..."
cp "${REPO_DIR}/scripts/ops/env.sh" "${PROOF_ROOT}/env.sh"
chmod +x "${PROOF_ROOT}/env.sh" "${REPO_DIR}/scripts/ops/"*.sh

# shellcheck disable=SC1091
source "${PROOF_ROOT}/env.sh"
CUDA_VISIBLE_DEVICES="" python - <<'PY'
import torch, warp, isaaclab, locolab, z_rl, proof_parkour, proof_rl
import gymnasium as gym
import proof_parkour.tasks  # noqa: F401
tasks = sorted(k for k in gym.envs.registry.keys() if "Proof" in k or "Parkour" in k)
print("torch:", torch.__version__, "| cuda built:", torch.version.cuda)
print("warp:", warp.__version__)
print("registered PROOF tasks:")
for t in tasks:
    print("  -", t)
PY
echo "[DONE] PROOF isolated environment ready at ${PROOF_ROOT}"
