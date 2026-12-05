#!/usr/bin/env bash
# Auto-sync for workstream C (runs every minute from a systemd user timer, see vision/CLAUDE.md).
# 1. Commits changes under vision/ only (never other workstreams' folders or common/).
# 2. Pulls teammates' commits (rebase, local edits elsewhere are stashed and restored).
# 3. Pushes to origin main.
# Skips quietly while a rebase/merge is in progress or when not on main. Log: systemctl --user status vision-autosync.service
set -u
cd "$(dirname "$0")/.." || exit 1
exec 9>/tmp/vision-autosync.lock
flock -n 9 || exit 0

if [ -d .git/rebase-merge ] || [ -d .git/rebase-apply ] || [ -f .git/MERGE_HEAD ]; then
  echo "rebase/merge in progress, skipping"; exit 0
fi
branch=$(git symbolic-ref --short HEAD 2>/dev/null)
[ "$branch" = main ] || { echo "on '$branch', not main, skipping"; exit 0; }

if [ -n "$(git status --porcelain -- vision)" ]; then
  git add -A -- vision
  git commit -q -m "vision: auto-sync $(date '+%a %H:%M')" -- vision && echo "committed: $(git log -1 --stat --format= | tail -1)"
fi

if ! git pull -q --rebase --autostash origin main; then
  git rebase --abort 2>/dev/null
  echo "pull failed (conflict or network); nothing pushed, fix by hand"; exit 1
fi

if [ -n "$(git rev-list origin/main..HEAD 2>/dev/null)" ]; then
  git push -q origin HEAD:main && echo "pushed $(git rev-parse --short HEAD)" || echo "push failed"
fi
