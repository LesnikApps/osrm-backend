#!/bin/bash

set -e -u

if [ ! -f docs/http.md ] ; then
    echo "This script should be run from the repository root directory"
    exit 1
fi

# Optional: pass a subpath to serve the docs from, e.g. /docs/v1.2.3/
# Usage: ./scripts/build_api_docs.sh /docs/v1.2.3/
# Defaults to / for serving from the root of a static server.
DOCS_BASE="${1:-/}"

# Clean up previous version
rm -rf build/docs

mkdir -p build/docs

# Build static site with VitePress
DOCS_BASE="${DOCS_BASE}" npx vitepress build docs

# Copy the built site contents to build/docs (site root directly under build/docs)
cp -a docs/.vitepress/dist/. build/docs/
