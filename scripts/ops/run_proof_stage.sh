#!/usr/bin/env bash
# =============================================================================
# Stage runner helpers for PROOF Go2 (Unitree head-top 30-deg D435i mount).
#
# Usage:
#   bash scripts/ops/run_proof_stage.sh smoke_teacher
#   bash scripts/ops/run_proof_stage.sh smoke_student <TEACHER_CKPT>
#   bash scripts/ops/run_proof_stage.sh stage1_teacher_pretrain [EXTRA_ARGS...]
#   bash scripts/ops/run_proof_stage.sh stage2_teacher_parkour [EXTRA_ARGS...]
#   bash scripts/ops/run_proof_stage.sh stage3_student_gru <TEACHER_CKPT> [EXTRA_ARGS...]
#   bash scripts/ops/run_proof_stage.sh stage3_student_rssm <TEACHER_CKPT> [EXTRA_ARGS...]
#   bash scripts/ops/run_proof_stage.sh export_student <TASK> <STUDENT_CKPT>
# =============================================================================
set -euo pipefail

STAGE="${1:-}"
if [[ -z "${STAGE}" ]]; then
    echo "Usage: $0 <smoke_teacher|smoke_student|stage1_teacher_pretrain|stage2_teacher_parkour|stage3_student_gru|stage3_student_rssm|export_student> [...]" >&2
    exit 2
fi
shift

case "${STAGE}" in
    smoke_teacher)
        exec python scripts/z_rl/train.py \
            --task Proof-Heightmap-Parkour-PPO-Go2 \
            --physics ovphysx \
            --num_envs 256 \
            --max_iterations 20 \
            --pretrain_terrain \
            --logger tensorboard \
            --run_name smoke_teacher \
            "$@"
        ;;
    smoke_student)
        if [[ $# -lt 1 ]]; then
            echo "Usage: $0 smoke_student <TEACHER_CKPT> [EXTRA_ARGS...]" >&2
            exit 2
        fi
        TEACHER_CKPT="$1"
        shift
        exec python scripts/z_rl/train.py \
            --task Proof-Vision-Parkour-Distill-Go2 \
            --physics ovphysx \
            --num_envs 128 \
            --max_iterations 10 \
            --teacher_checkpoint "${TEACHER_CKPT}" \
            --logger tensorboard \
            --run_name smoke_student_30deg \
            "$@"
        ;;
    stage1_teacher_pretrain)
        exec python scripts/z_rl/train.py \
            --task Proof-Heightmap-Parkour-PPO-Go2 \
            --physics ovphysx \
            --num_envs 4096 \
            --max_iterations 1500 \
            --pretrain_terrain \
            --logger tensorboard \
            --run_name teacher_pretrain \
            "$@"
        ;;
    stage2_teacher_parkour)
        exec python scripts/z_rl/train.py \
            --task Proof-Heightmap-Parkour-PPO-Go2 \
            --physics ovphysx \
            --num_envs 4096 \
            --max_iterations 8500 \
            --resume \
            --logger tensorboard \
            --run_name teacher_parkour \
            "$@"
        ;;
    stage3_student_gru)
        if [[ $# -lt 1 ]]; then
            echo "Usage: $0 stage3_student_gru <TEACHER_CKPT> [EXTRA_ARGS...]" >&2
            exit 2
        fi
        TEACHER_CKPT="$1"
        shift
        exec python scripts/z_rl/train.py \
            --task Proof-Vision-Parkour-Distill-Go2 \
            --physics ovphysx \
            --num_envs 4096 \
            --max_iterations 10000 \
            --teacher_checkpoint "${TEACHER_CKPT}" \
            --logger tensorboard \
            --run_name student_gru_30deg \
            "$@"
        ;;
    stage3_student_rssm)
        if [[ $# -lt 1 ]]; then
            echo "Usage: $0 stage3_student_rssm <TEACHER_CKPT> [EXTRA_ARGS...]" >&2
            exit 2
        fi
        TEACHER_CKPT="$1"
        shift
        exec python scripts/z_rl/train.py \
            --task Parkour-Vision-Parkour-RSSM-Distill-Go2 \
            --physics ovphysx \
            --num_envs 4096 \
            --max_iterations 10000 \
            --teacher_checkpoint "${TEACHER_CKPT}" \
            --logger tensorboard \
            --run_name student_rssm_30deg \
            "$@"
        ;;
    export_student)
        if [[ $# -lt 2 ]]; then
            echo "Usage: $0 export_student <TASK> <STUDENT_CKPT> [EXTRA_ARGS...]" >&2
            exit 2
        fi
        TASK="$1"
        CKPT="$2"
        shift 2
        exec python scripts/z_rl/play.py \
            --task "${TASK}" \
            --physics ovphysx \
            --num_envs 1 \
            --checkpoint "${CKPT}" \
            --export_only \
            "$@"
        ;;
    *)
        echo "Unknown stage: ${STAGE}" >&2
        exit 2
        ;;
esac
