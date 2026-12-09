#!/usr/bin/env bash
# Serve one PEAR station session on two or four A100s through a local SSH forward.
set -euo pipefail

RECIPE_DIR=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$RECIPE_DIR/../../../.." && pwd)
WORK_DIR=${WORK_DIR:?the PEAR work directory}
GPUS=${GPUS:-2,1}
PORT=${PORT:-8000}
NAME=${NAME:-pear}
DRAFT=${DRAFT:-$WORK_DIR/models/Qwen3.8-27B-DFlash2}
RUN=${RUN:?the directory for logs and compilation caches}
WEIGHT_FORMAT=${WEIGHT_FORMAT:-nvfp4}

if [[ ! $GPUS =~ ^[0-9]+,[0-9]+(,[0-9]+,[0-9]+)?$ ]]; then
  printf 'GPUS must list two or four nvidia-smi indices, for example 5,6 or 1,2,5,6.\n' >&2
  exit 1
fi
IFS=, read -r -a gpu_indices <<< "$GPUS"
TP_SIZE=${#gpu_indices[@]}

case "$WEIGHT_FORMAT" in
  bf16)
    MODEL=${MODEL:-$WORK_DIR/models/Qwen3.8-27B-PEAR}
    SERVER_ENV=${SERVER_ENV:-$WORK_DIR/envs/vllm033}
    if ((TP_SIZE == 2)); then
      MAX_MODEL_LEN=${MAX_MODEL_LEN:-65536}
      GPU_MEMORY_PERCENT=88
    else
      MAX_MODEL_LEN=${MAX_MODEL_LEN:-260096}
      GPU_MEMORY_PERCENT=86
    fi
    backend_args=(--attention-backend TRITON_ATTN --mm-encoder-attn-backend FLASH_ATTN)
    ;;
  nvfp4)
    MODEL=${MODEL:-$WORK_DIR/models/Qwen3.8-27B-PEAR-NVFP4}
    SERVER_ENV=${SERVER_ENV:-$WORK_DIR/envs/verl}
    MAX_MODEL_LEN=${MAX_MODEL_LEN:-260096}
    GPU_MEMORY_PERCENT=75
    backend_args=(--linear-backend marlin)
    ;;
  *)
    printf 'WEIGHT_FORMAT must be bf16 or nvfp4.\n' >&2
    exit 1
    ;;
esac

# Three 640x480 frames per round, 906 tokens with their markers. Measured rounds
# use about 3.7k tokens in total (~70 rounds at 260096, ~35 at 131072, ~17 at
# 65536). Default image caps: 180 (60 rounds) at 260096, 120 at 131072, 60 below.
if ((MAX_MODEL_LEN >= 260096)); then
  MAX_IMAGES=${MAX_IMAGES:-180}
elif ((MAX_MODEL_LEN >= 131072)); then
  MAX_IMAGES=${MAX_IMAGES:-120}
else
  MAX_IMAGES=${MAX_IMAGES:-60}
fi
# Keep space outside the vLLM budget for CUDA Graphs and runtime allocations.
GRAPH_MARGIN_MIB=4096

gpu_uuids=()
can_start=1
for gpu in "${gpu_indices[@]}"; do
  memory=$(nvidia-smi -i "$gpu" --query-gpu=uuid,memory.total,memory.used,memory.free \
    --format=csv,noheader,nounits)
  IFS=, read -r uuid total_mib used_mib free_mib <<< "${memory// /}"
  if [[ " ${gpu_uuids[*]} " == *" $uuid "* ]]; then
    printf 'GPUS must select distinct cards.\n' >&2
    exit 1
  fi
  gpu_uuids+=("$uuid")
  required_mib=$(((total_mib * GPU_MEMORY_PERCENT + 99) / 100 + GRAPH_MARGIN_MIB))
  printf 'GPU %s: used %s MiB / %s MiB, free %s MiB, requires %s MiB free\n' \
    "$gpu" "$used_mib" "$total_mib" "$free_mib" "$required_mib"
  if ((free_mib < required_mib)); then
    can_start=0
  fi
done
if ((can_start == 0)); then
  printf 'Selected GPUs are unavailable. vLLM was not started.\n' >&2
  exit 1
fi

if [[ ! -d $MODEL || ! -d $DRAFT ]]; then
  printf 'MODEL and DRAFT must be existing local directories: %s, %s\n' "$MODEL" "$DRAFT" >&2
  exit 1
fi

# nvidia-smi indices can be enumerated differently by CUDA. Keep rank order by UUID.
printf -v cuda_devices '%s,' "${gpu_uuids[@]}"
export CUDA_VISIBLE_DEVICES=${cuda_devices%,}
export PYTHONDONTWRITEBYTECODE=1 HF_HUB_OFFLINE=1
LOCAL_DIR=$RUN/cache
# shellcheck source=../../../../scripts/gpu_process_variables.sh
source "$ROOT/scripts/gpu_process_variables.sh" "$SERVER_ENV"

if [[ $WEIGHT_FORMAT == bf16 ]]; then
  # Match the CUDA 13.0 runtime headers used to compile FlashInfer's sampling kernels.
  export CUDA_HOME=/usr/local/cuda-13.0 CUDA_PATH=/usr/local/cuda-13.0
  export FLASHINFER_NVCC=$CUDA_HOME/bin/nvcc VLLM_USE_V2_MODEL_RUNNER=1
  export PATH="$CUDA_HOME/bin:$PATH"
fi

speculative_config=$("$SERVER_ENV/bin/python" -c '
import json
import sys

config = {
    "method": "dflash",
    "model": sys.argv[1],
    "num_speculative_tokens": 7,
    "draft_sample_method": "probabilistic",
}
if sys.argv[2] == "bf16":
    config["attention_backend"] = "FLASH_ATTN"
print(json.dumps(config))' "$DRAFT" "$WEIGHT_FORMAT")
# The dimensions size the vision profiling input. The count limits all images
# in a request, including older frames referenced by UUID.
printf -v mm_limit '{"image":{"count":%d,"width":640,"height":480},"video":0}' "$MAX_IMAGES"

mkdir -p "$RUN"
printf 'Serving %s on 127.0.0.1:%s, %s, TP=%s, context %s tokens, up to %s images per request\n' \
  "$NAME" "$PORT" "$WEIGHT_FORMAT" "$TP_SIZE" "$MAX_MODEL_LEN" "$MAX_IMAGES"
"$SERVER_ENV/bin/vllm" serve "$MODEL" \
  --host 127.0.0.1 --port "$PORT" --served-model-name "$NAME" \
  --tensor-parallel-size "$TP_SIZE" --distributed-executor-backend mp \
  "${backend_args[@]}" --dtype bfloat16 --reasoning-parser qwen3 \
  --gpu-memory-utilization "0.$GPU_MEMORY_PERCENT" \
  --max-num-seqs 1 --max-num-batched-tokens 8192 --enable-prefix-caching \
  --max-model-len "$MAX_MODEL_LEN" --limit-mm-per-prompt "$mm_limit" \
  --speculative-config "$speculative_config" \
  --compilation-config '{"cudagraph_mode":"FULL_DECODE_ONLY","cudagraph_capture_sizes":[1,8]}' \
  2>&1 | tee -a "$RUN/server.log"
