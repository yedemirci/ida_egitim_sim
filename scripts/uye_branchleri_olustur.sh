#!/bin/bash
# ============================================================
# uye_branchleri_olustur.sh — TAKIM LİDERİ İÇİN
# Her üyeye main'den "uye/<ad>" branch'i açar, içine adı doldurulmuş
# gorevler/<ad>/RAPOR.md koyar ve GitHub'a gönderir.
# ============================================================
# Kullanım:
#   scripts/uye_branchleri_olustur.sh "Ahmet Yılmaz" "Ayşe Kaya" ...
#
# - Türkçe karakterler branch adında sadeleşir: "Ayşe Kaya" → uye/ayse-kaya
# - GitHub'da zaten olan branch'e DOKUNMAZ (tekrar çalıştırmak güvenli)
# - Senin şu an açık branch'ine/dosyalarına dokunmaz (geçici worktree kullanır)

set -e
KOK="$(cd "$(dirname "$0")/.." && pwd)"
cd "$KOK"
[ $# -gt 0 ] || { sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }

sadelestir() {
    echo "$1" | sed 's/ç/c/g; s/Ç/c/g; s/ğ/g/g; s/Ğ/g/g; s/ı/i/g; s/İ/i/g;
                     s/ö/o/g; s/Ö/o/g; s/ş/s/g; s/Ş/s/g; s/ü/u/g; s/Ü/u/g' \
      | tr '[:upper:]' '[:lower:]' | sed 's/[^a-z0-9]\+/-/g; s/^-//; s/-$//'
}

git fetch -q origin
GECICI="$(mktemp -d)"
trap 'git worktree remove --force "$GECICI/wt" 2>/dev/null; rm -rf "$GECICI"' EXIT

for AD in "$@"; do
    SLUG="$(sadelestir "$AD")"
    BRANCH="uye/$SLUG"
    if git ls-remote --exit-code --heads origin "$BRANCH" >/dev/null 2>&1; then
        echo "⏭️  $BRANCH zaten var — atlandı"
        continue
    fi
    git worktree add -q -b "$BRANCH" "$GECICI/wt" origin/main
    mkdir -p "$GECICI/wt/gorevler/$SLUG"
    sed "s/{AD}/$AD/g; s/{SLUG}/$SLUG/g" gorevler/_SABLON/RAPOR.md \
        > "$GECICI/wt/gorevler/$SLUG/RAPOR.md"
    git -C "$GECICI/wt" add "gorevler/$SLUG/RAPOR.md"
    git -C "$GECICI/wt" commit -q -m "Görev klasörü: $AD"
    git -C "$GECICI/wt" push -q -u origin "$BRANCH"
    git worktree remove --force "$GECICI/wt"
    git branch -q -D "$BRANCH"      # yerel kopyayı bırakma; GitHub'da duruyor
    echo "✅ $BRANCH açıldı  ($AD)"
done

echo
echo "GitHub'daki üye branch'leri:"
git ls-remote --heads origin 'uye/*' | sed 's#.*refs/heads/#  #'
