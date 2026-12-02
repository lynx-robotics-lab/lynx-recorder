#!/usr/bin/env bash
# Publish the signed apt index for a version that is already a GitHub Release (v<VERSION>, both debs attached).
# Usage: packaging/publish-apt.sh <VERSION>        e.g. packaging/publish-apt.sh 0.4.1
# Each codename is a flat apt repo in release tag apt-<codename> holding only Packages/Release/InRelease and the key.
# Its Filename entries point at ../v<VERSION>/<deb> (GitHub resolves the dot-dot), so no deb is uploaded twice.
set -euo pipefail
VERSION="${1:?usage: $0 <VERSION>}"
REPO=lynx-robotics-lab/lynx-recorder
KEY_UID="Lynx Recorder apt signing"
cd "$(dirname "${BASH_SOURCE[0]}")/.."

# ponytail: unprotected signing key in this user's ~/.gnupg; back it up (gpg --export-secret-keys), move to CI if others release.
gpg --list-secret-keys "$KEY_UID" >/dev/null 2>&1 || gpg --batch --passphrase '' --quick-gen-key "$KEY_UID" ed25519 sign never
W="$(mktemp -d)"; trap 'rm -rf "$W"' EXIT
gpg --export "$KEY_UID" > "$W/lynx-recorder.gpg"

for CODENAME in jammy noble; do
  DEB="$PWD/dist/lynx-recorder_${VERSION}~${CODENAME}_amd64.deb"
  ASSET="lynx-recorder_${VERSION}.${CODENAME}_amd64.deb"   # GitHub turns ~ into . in asset names
  [ -f "$DEB" ] || { echo "missing $DEB" >&2; exit 1; }
  have="$(gh api "repos/$REPO/releases/tags/v$VERSION" --jq ".assets[]|select(.name==\"$ASSET\").digest")"
  [ "$have" = "sha256:$(sha256sum "$DEB" | cut -d' ' -f1)" ] \
    || { echo "$ASSET on release v$VERSION is missing or differs from $DEB" >&2; exit 1; }

  R="$W/$CODENAME"; mkdir -p "$R/scan"; ln -s "$DEB" "$R/scan/$ASSET"
  ( cd "$R/scan" && apt-ftparchive packages . ) | sed "s|^Filename: \./|Filename: ../v$VERSION/|" > "$R/Packages"
  gzip -9nk "$R/Packages"
  ( cd "$R" && apt-ftparchive -o APT::FTPArchive::Release::Origin="Lynx Robotics Lab" \
      -o APT::FTPArchive::Release::Label="Lynx Recorder" -o APT::FTPArchive::Release::Suite="$CODENAME" \
      -o APT::FTPArchive::Release::Codename="$CODENAME" -o APT::FTPArchive::Release::Architectures=amd64 \
      release . > "$W/Release.$CODENAME" ) && mv "$W/Release.$CODENAME" "$R/Release"
  gpg --batch --yes --local-user "$KEY_UID" --clearsign -o "$R/InRelease" "$R/Release"
  gpg --batch --yes --local-user "$KEY_UID" -abs -o "$R/Release.gpg" "$R/Release"

  gh release view "apt-$CODENAME" -R "$REPO" >/dev/null 2>&1 || gh release create "apt-$CODENAME" -R "$REPO" --prerelease \
    --title "apt repository (Ubuntu $CODENAME)" --notes "apt index for Lynx Recorder on Ubuntu $CODENAME. Not a release: see the README's Install section."
  gh release upload "apt-$CODENAME" -R "$REPO" --clobber \
    "$R/Packages" "$R/Packages.gz" "$R/Release" "$R/InRelease" "$R/Release.gpg" "$W/lynx-recorder.gpg"
  echo "apt-$CODENAME -> v$VERSION"
done
