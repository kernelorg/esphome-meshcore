#!/usr/bin/env bash
# Copy the MeshCore sources this component builds on, unmodified, from an upstream ref.
# Usage: tools/update-upstream.sh [git-ref]   (default: the ref in libs/MeshCore/UPSTREAM)
set -euo pipefail
cd "$(dirname "$0")/.."
LIB=libs/MeshCore
REF="${1:-$(sed -n 's/^ref: //p' "$LIB/UPSTREAM")}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
git clone -q --depth 1 --branch "$REF" https://github.com/meshcore-dev/MeshCore "$TMP/mc"
COMMIT="$(git -C "$TMP/mc" rev-parse HEAD)"

FILES=(
  src/MeshCore.h src/Dispatcher.h src/Dispatcher.cpp src/Mesh.h src/Mesh.cpp
  src/Packet.h src/Packet.cpp src/Identity.h src/Identity.cpp src/Utils.h src/Utils.cpp
  src/helpers/BaseChatMesh.h src/helpers/BaseChatMesh.cpp
  src/helpers/AdvertDataHelpers.h src/helpers/AdvertDataHelpers.cpp
  src/helpers/TxtDataHelpers.h src/helpers/TxtDataHelpers.cpp
  src/helpers/StaticPoolPacketManager.h src/helpers/StaticPoolPacketManager.cpp
  src/helpers/ContactInfo.h src/helpers/ChannelDetails.h src/helpers/UTF8Helpers.h
  src/helpers/BaseSerialInterface.h src/helpers/ReplyEchoGuard.h
)
rm -rf "$LIB/src" "$LIB/ed25519"
for f in "${FILES[@]}"; do
  install -D -m 644 "$TMP/mc/$f" "$LIB/$f"
done
mkdir -p "$LIB/ed25519"
cp "$TMP/mc"/lib/ed25519/*.{c,h} "$LIB/ed25519/"
cp "$TMP/mc/license.txt" "$LIB/LICENSE-MeshCore.txt"
[ -f "$TMP/mc/lib/ed25519/license.txt" ] && cp "$TMP/mc/lib/ed25519/license.txt" "$LIB/ed25519/license.txt"
printf 'ref: %s\ncommit: %s\n' "$REF" "$COMMIT" > "$LIB/UPSTREAM"
echo "MeshCore $REF ($COMMIT) copied to $LIB"
