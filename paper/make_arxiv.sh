#!/usr/bin/env bash
# Build paper.pdf and the arXiv source bundle paper/arxiv.tar.gz (pdfLaTeX, no external .bib).
set -euo pipefail
cd "$(dirname "$0")"
latexmk -pdf -interaction=nonstopmode -halt-on-error paper.tex >/dev/null
out=$(mktemp -d)
mkdir -p "$out/figures"
cp paper.tex numbers.tex numbers_fleet.tex numbers_sitl.tex table_*.tex "$out/"
# only figures the paper uses, as PDF
for f in $(grep -o 'includegraphics\[[^]]*\]{[^}]*}' paper.tex | sed 's/.*{\(.*\)}/\1/'); do
  cp "figures/$f.pdf" "$out/figures/"
done
(cd "$out" && pdflatex -interaction=nonstopmode -halt-on-error paper.tex >/dev/null \
  && pdflatex -interaction=nonstopmode -halt-on-error paper.tex >/dev/null \
  && rm -f paper.pdf paper.aux paper.log paper.out)
tar -czf arxiv.tar.gz -C "$out" .
rm -rf "$out"
echo "paper/arxiv.tar.gz: $(tar -tzf arxiv.tar.gz | wc -l) files, compiles cleanly with pdflatex"
