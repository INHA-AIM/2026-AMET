# Development workflow

## Direct-main workflow

Small, complete changes go directly to `main`:

```bash
git pull --rebase origin main
./scripts/check.sh --quick
git add <files>
git commit -m "<one logical change>"
git push origin main
```

Never force-push `main`. If push is rejected, rebase on the latest remote `main`,
rerun the quick checks, and push normally. The author of a failing `main` build
owns the immediate fix or revert.

Use a short `exp/<topic>` or `refactor/<topic>` branch only when work explores an
alternative, breaks a shared contract, cannot preserve the default launch, or
will remain unfinished across multiple sessions. Delete it after integration.

Coordinate before modifying shared hot spots: `amet_msgs`, `amet_bringup`,
`run.sh`, Docker/CI, and common profile configuration. Repository ownership files
are advisory; package boundaries are not exclusive ownership boundaries.

## Checks

Run `./scripts/bootstrap.sh` once per clone to install the tracked pre-push hook.
The hook performs quick structural, syntax, build, and test checks. CI repeats the
full build and adds the mock end-to-end test.

Do not commit credentials, personal absolute paths, model binaries, recordings,
or competition datasets.
