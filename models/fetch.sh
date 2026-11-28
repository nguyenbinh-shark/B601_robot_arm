#!/usr/bin/env bash
set -euo pipefail
model_dir=$(rtk dirname -- "$(rtk realpath -- "${BASH_SOURCE[0]}")")
upstream="$model_dir/upstream"
revision=7c85670dd922af13c16cf90278fb2280b675b00d
if [[ -e "$upstream" ]]; then
    [[ -f "$upstream/REVISION" && $(<"$upstream/REVISION") == "$revision" ]]
    exit
fi
scratch=$(rtk mktemp -d "$model_dir/.fetch.XXXXXX")
trap 'rtk rm -rf -- "$scratch"' EXIT
rtk git init -q "$scratch/repo"
rtk git -C "$scratch/repo" remote add origin https://github.com/Seeed-Projects/reBot-DevArm.git
rtk git -C "$scratch/repo" config remote.origin.promisor true
rtk git -C "$scratch/repo" config remote.origin.partialclonefilter blob:none
rtk git -C "$scratch/repo" fetch --depth 1 --filter=blob:none origin "$revision"
rtk git -C "$scratch/repo" checkout FETCH_HEAD -- LICENSE Rebot_Arm_description/RS Rebot_Arm_description/README.md hardware/reBot_B601_RS/README.md
rtk mkdir "$scratch/export"
rtk mv "$scratch/repo"/{LICENSE,Rebot_Arm_description,hardware} "$scratch/export/"
rtk printf '%s\n' "$revision" > "$scratch/export/REVISION"
rtk mv -T "$scratch/export" "$upstream"
