#!/usr/bin/env bash
# Build self-contained linux/arm64 Point-LIO + PROOF Nav Docker image on WSL/x86_64
# and export a compressed tarball ready to `scp` + `docker load` onto offline Go2 Jetson Orin NX.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT_TAR="${1:-/tmp/proof_go2_pointlio_nav_arm64.tar.gz}"
IMAGE_TAG="proof-go2-pointlio-nav:humble"

cd "${REPO_ROOT}"
echo "[1/3] Ensuring QEMU binfmt support for linux/arm64..."
if ! docker buildx ls | grep -q "linux/arm64"; then
  docker run --privileged --rm tonistiigi/binfmt --install arm64
fi

echo "[2/3] Building ${IMAGE_TAG} (linux/arm64)..."
docker buildx build \
  --platform linux/arm64 \
  -f deploy/slam/Dockerfile.pointlio_arm64 \
  -t "${IMAGE_TAG}" \
  --load \
  .

echo "[3/3] Exporting compressed tarball -> ${OUT_TAR}..."
docker save "${IMAGE_TAG}" | gzip -1 > "${OUT_TAR}"
ls -lh "${OUT_TAR}"
echo "DONE! Copy ${OUT_TAR} to Go2 Jetson Orin NX and run: docker load -i $(basename "${OUT_TAR}")"
