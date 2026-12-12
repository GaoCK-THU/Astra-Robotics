#!/bin/sh
set -eu
cd "$(dirname "$0")"
if [ -x ../../node_modules/.bin/esbuild ]; then
    export ESBUILD="${ESBUILD:-../../node_modules/.bin/esbuild}"
fi
node render.cjs "$@"
