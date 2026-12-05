#!/bin/sh
# Prints the version of a build of cake-autorate-ros (main.version) from git:
#   v0.1.13-abc1234         the commit has the tag v0.1.13
#   v0.1.13-2-gabc1234      2 commits after the tag v0.1.13
#   dev-abc1234             no tag v* in the history
# The same commit gives the same version in the workflow of main and of the
# tag (the image sha-<7> of both). Needs the tags: checkout with
# fetch-depth: 0.
set -eu
sha=$(git rev-parse --short=7 HEAD)
if tag=$(git describe --tags --exact-match --match 'v*' HEAD 2>/dev/null); then
	echo "$tag-$sha"
elif desc=$(git describe --tags --match 'v*' --abbrev=7 HEAD 2>/dev/null); then
	echo "$desc"
else
	echo "dev-$sha"
fi
