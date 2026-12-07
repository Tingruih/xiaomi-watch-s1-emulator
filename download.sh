#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="$SCRIPT_DIR/firmware"
OUT_FILE="$OUT_DIR/Xiaomi-Watch-S1-Global-1.4.174-OTA.bin"
PART_FILE="$OUT_FILE.part"

# Pre-signed Xiaomi FDS URL (valid until 2027-10-27 UTC); pass a custom URL as $1 if expired.
DEFAULT_URL="https://sg-res-abroad-cdn.home.mi.com/default/9a4394338764029800b68f2498a3b421_upd_midr.watch.k62a.bin?GalaxyAccessKeyId=5721718224520&Expires=1824616816731&Signature=tiflLUoAwcwjWqgJFf9C0SrIoeU="
EXPECTED_SHA256="33d41f2a77a652095498ec9e34b4c6c08870883ad23fbe5335ee35109b81abd0"
URL="${1:-$DEFAULT_URL}"

sha256_file() {
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "$1" | awk '{print $1}'
  elif command -v shasum >/dev/null 2>&1; then
    shasum -a 256 "$1" | awk '{print $1}'
  else
    echo "Error: neither sha256sum nor shasum found." >&2
    exit 1
  fi
}

if [[ -f "$OUT_FILE" ]]; then
  actual="$(sha256_file "$OUT_FILE")"
  if [[ "$actual" == "$EXPECTED_SHA256" ]]; then
    echo "Firmware already exists and SHA-256 verified: $OUT_FILE"
    exit 0
  fi
  echo "Warning: existing file SHA-256 mismatch ($actual); re-downloading." >&2
fi

mkdir -p "$OUT_DIR"

echo "Downloading Xiaomi Watch S1 Global 1.4.174 OTA..."
curl --fail --location --show-error --continue-at - --output "$PART_FILE" "$URL"

actual="$(sha256_file "$PART_FILE")"
if [[ "$actual" != "$EXPECTED_SHA256" ]]; then
  echo "Error: SHA-256 verification failed." >&2
  echo "  Expected: $EXPECTED_SHA256" >&2
  echo "  Actual:   $actual" >&2
  echo "Remove $PART_FILE and retry, or pass a custom URL: ./download.sh <URL>" >&2
  exit 1
fi

mv "$PART_FILE" "$OUT_FILE"
echo "Download and verification complete: $OUT_FILE"
