#!/usr/bin/env bash
# Build both manuscripts. Recompile the preprint using only the uploaded files.
set -euo pipefail
cd "$(dirname "$0")"
if [[ -d ../.venv/tex ]]; then export TEXINPUTS="$(cd .. && pwd)/.venv/tex//:${TEXINPUTS:-}"; fi
for name in paper iros; do
  latexmk -pdf -interaction=nonstopmode -halt-on-error "$name.tex"
  if grep -E 'undefined (references|citations)|^Overfull|multiply defined' "$name.log"; then exit 1; fi
done
out=$(mktemp -d)
mkdir -p "$out/figures"
cp paper.tex numbers{,_fleet,_sitl}.tex table_*.tex context.tex recent.tex checks.tex braking.tex followup.tex "$out/"
for f in timelines topview errors separation noise ablation fleet gap sitl paired braking; do
  cp "figures/$f.pdf" "$out/figures/"
done
tar -czf arxiv.tar.gz -C "$out" .
check=$(mktemp -d)
tar -xzf arxiv.tar.gz -C "$check"
(cd "$check" && latexmk -pdf -interaction=nonstopmode -halt-on-error paper.tex)
diff -u <(pdftotext paper.pdf -) <(pdftotext "$check/paper.pdf" -)
pdfinfo paper.pdf | grep Pages
pdfinfo iros.pdf | grep Pages
