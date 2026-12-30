#!/usr/bin/env bash
# Download the K3 navigation weights into the current user's Robot SDK model cache.
set -euo pipefail

readonly MODEL_ROOT="${HOME:?}/.cache/models/vision"
readonly MODEL_URL="https://archive.spacemit.com/spacemit-ai/model_zoo/vision"
readonly PERCEPTION_URL="https://raw.githubusercontent.com/spacemit-robotics/perception"
readonly PERCEPTION_REV="5cfa1ace513a922cdec83bb426194b32926542f7"

case "${1:-}" in
    -h|--help)
        echo "Usage: $0 [--las2-only|--verify-only]"
        echo "Download LAS2 for depth and landmarks, CosPlace and ALIKED to $MODEL_ROOT."
        echo "Use --verify-only to check all four weights offline."
        exit 0
        ;;
    ""|--las2-only|--verify-only) ;;
    *) echo "Usage: $0 [--las2-only|--verify-only]" >&2; exit 2 ;;
esac
if (( $# > 1 )); then
    echo "Usage: $0 [--las2-only|--verify-only]" >&2
    exit 2
fi

readonly MODE=${1:-}
if [[ $MODE != --verify-only ]]; then
    mkdir -p "$MODEL_ROOT"
    DOWNLOAD_DIR=$(mktemp -d "$MODEL_ROOT/.navigation.XXXXXXXX")
    readonly DOWNLOAD_DIR
    trap 'rm -rf -- "$DOWNLOAD_DIR"' EXIT
fi

# Verify existing files too. Some incompatible LAS2 exports share a filename.
# Arguments are the model URL, relative cache path and expected SHA-256.
download_model() {
    local url=$1 cache_path=$2 digest=$3
    local target="$MODEL_ROOT/$cache_path"
    if [[ -e "$target" || -L "$target" ]]; then
        if ! printf '%s  %s\n' "$digest" "$target" | sha256sum -c -; then
            echo "Checksum mismatch. Move the existing file aside and retry: $target" >&2
            return 1
        fi
        return 0
    fi
    if [[ $MODE == --verify-only ]]; then
        echo "Missing $target. Run bash tools/download_navigation_models.sh first." >&2
        return 1
    fi
    local temporary="$DOWNLOAD_DIR/${cache_path##*/}"
    mkdir -p "$(dirname -- "$target")"
    wget --https-only --timeout=30 --tries=3 -nv -O "$temporary" "$url"
    if ! printf '%s  %s\n' "$digest" "$temporary" | sha256sum -c --status -; then
        echo "Downloaded file failed verification: $url" >&2
        return 1
    fi
    mv -- "$temporary" "$target"
    printf 'Verified %s\n' "$target"
}

readonly LAS2="LAS2_M_288x384.fp16.onnx"
download_model "$MODEL_URL/stereo_depth/$LAS2" "$LAS2" \
    aa4f22f0f2433dc317ae3fa028549b9e228200c117d95121e19cfa0f1615145a
if [[ $MODE != --las2-only ]]; then
    # The VLF2 helper uses the LAS2 export accepting RGB tensors in [0,255].
    # The ROS ExternalStereo node uses the separately normalized export above.
    download_model "$PERCEPTION_URL/$PERCEPTION_REV/stereo_matching/model/$LAS2" \
        "las2_tensor/$LAS2" daef9f5c3e2181116bde4d045dcb8338fe519fc46ec5e82fc41961d590c3ba9a
    download_model "$MODEL_URL/cosplace/cosplace_resnet50_512.q.onnx" \
        cosplace/cosplace_resnet50_512.q.onnx \
        fc1667e25f4c540303b9cc75c41c8a66283fb93c9c2d508976af657ea77cbb5e
    download_model "$MODEL_URL/aliked/aliked-np_fp16.func.onnx" aliked/aliked-np_fp16.func.onnx \
        1c2b1f22501a4077b974ac6a0399fdf54e178c418f96b46941c3cc62dee62fbd
fi
