production 源码增量包（不含 dist/）

起始提交 4006e140638849ac4d326cc9b44f5f92097df9be
目标提交 afa6b0022de1f42e85b3cd9a1bb59c0f542e539c
本包从 4006e14 起步，涵盖 85ff83a 与 afa6b00 两个提交的源码、配置、地图、文档与测试改动，共 209 项（新增 81、修改 128、删除 0），目标清单 759 份文件。不包含 dist/ 下已提交的发布生成物（旧全量包、离线复制分片、证据 zip 等），因此只有 3 片。它取代并撤回带 dist 的 dist/delta-4006e14-to-afa6b0022d（120 片）以及基线选错的 dist/delta-85ff83a-to-afa6b0022d。
基线目录为 4006e14 的 production 子树；其中 dist/ 下的内容不参与校验，可保持原样。还原出的新目录不含 dist/，如需保留发布产物请自行从旧目录复制 dist/。
本次有 3 片：part-000001.txt 与 part-000002.txt 各 519,907 字节，part-000003.txt 44,212 字节。仅复制 00-index.txt 和按序的 part-*.txt 即可，具体步骤见下文“内网粘贴和应用”。
索引 SHA-256 acf0a3537e6061e2ba10c185aa24f5345877ce1a0eb3c309d1f15b379fb7b199
整包 XZ SHA-256 e1dd7912a15a45d868fef1ae56f3210fc851333531f2b2d2f248293d374e287c
拼接文本 SHA-256 265ea534dc692775369847f7f61197cf4c9a508a92e38fce35ac266af653dd0c
已在独立导出的 4006e14 完整 production 子树（含 dist）上执行检查、基线校验、还原和逐文件比对，全部通过；也确认改动源码或加入未排除的多余文件会被基线校验拒绝。
这是源码更新。切换前按现场环境单独检查依赖，Studio 前端若使用静态构建，需在副本上使用已备好的离线依赖重新构建。请勿直接启动真实设备。
保留原目录及原运行环境，出现故障切回原目录。部署目录包含本地数据时请先分离并备份，脚本不会迁移数据。

# production 源码增量的离线复制与回滚

发送端需要 Git、Python 3.9+ 和标准库 lzma，下面的独立对照还使用 tar 和 diff。接收端只需要带 lzma 的 Python 3.9+，使用支持可执行位的 Linux 或 macOS 文件系统。请在独立目录操作，保留原目录，整个过程不需要启动服务。

## 推送后制作和独立验证

在目标提交的 `mobile_robot_platform/production` 下运行以下命令。先确认 HEAD 为已经推送的目标提交。命令将两个提交号固定下来，使用新的临时目录，不会切换当前工作树。发送端用 `--production` 指定其他检出目录时，工具按该目录相对于 Git 根的路径取子树。

```bash
set -eu
PY="$HOME/.mrp/studio-venv/bin/python"
REPO=$(git rev-parse --show-toplevel)
PREFIX=$(git rev-parse --show-prefix)
PREFIX=${PREFIX%/}
test "$PREFIX" = mobile_robot_platform/production
BASE=$(git rev-parse --verify '85ff83a^{commit}')
TARGET=$(git rev-parse --verify 'HEAD^{commit}')
mkdir -p /tmp/mrp-stage30/pack-delta
WORK=$(mktemp -d /tmp/mrp-stage30/pack-delta/release.XXXXXXXX)
export TMPDIR="$WORK"
echo "$WORK"
"$PY" -B -I tools/pack_delta.py --production "$PWD" --base "$BASE" --target "$TARGET" \
    --part-kib 512 --output "$WORK/parts"
mkdir "$WORK/base" "$WORK/expected"
git -C "$REPO" archive --format=tar -o "$WORK/base.tar" "$BASE:$PREFIX"
git -C "$REPO" archive --format=tar -o "$WORK/expected.tar" "$TARGET:$PREFIX"
tar -xf "$WORK/base.tar" -C "$WORK/base"
tar -xf "$WORK/expected.tar" -C "$WORK/expected"
INDEX="$WORK/parts/00-index.txt"
"$PY" -B -I "$INDEX" check
"$PY" -B -I "$INDEX" verify-base "$WORK/base"
"$PY" -B -I "$INDEX" apply "$WORK/base" "$WORK/restored"
"$PY" -B -I "$INDEX" verify-target "$WORK/restored"
"$PY" -B -I "$INDEX" verify-target "$WORK/expected"
diff -qr "$WORK/expected" "$WORK/restored"
"$PY" -B -I "$INDEX" verify-base "$WORK/base"
```

以上全部成功后再交付。检查输出的提交号和 `changes.json`。打包依据为两个提交中整个 production 子树的原始 Git blob，涵盖所有跟踪文件，包括已提交的生成物。工作树修改、暂存区内容、未跟踪产物和子树外文件不会被额外加入。Git 归档若被 export-ignore 或 export-subst 属性改变，独立验证会失败。此时先核查导出差异，不要跳过校验。

- `changes.json` 记录 A 新增、M 内容或可执行位变化、D 删除。改名按删除和新增处理。文件记录依次为 Git 模式、字节数、SHA-256。增量携带两棵树的完整清单和新增或内容变化的文件全文。
- `00-index.txt` 是可执行 Python 源码，含提交号、子树标识、逐片长度和摘要、拼接文本及 XZ 整包的 SHA-256。按顺序从 1 编号。`SHA256SUMS` 汇总索引、变更表和各片，可在发送端的 parts 目录用 `shasum -a 256 -c SHA256SUMS` 复核。
- `part-000001.txt` 起为 ASCII 分片。每片含编号和包标识，连 CRLF 在内不超过 512 KiB。可用 `--part-kib 256` 减小每片。不要混用旧版全量包的复制页面或索引。
- 通过可信渠道单独记录并传递索引 SHA-256、两个完整提交号和整包 SHA-256。摘要本身不认证发送方。未经核验不要执行收到的脚本。

可选：`--exclude PATH`（可重复，例如 `--exclude dist`）把指定路径前缀从基线树和目标树清单中都排除，只携带其余文件。此时 `verify-base`、`apply`、`verify-target` 允许目录中存在这些被排除路径下的任意内容且不比对，还原出的新目录也不含它们；索引的 `release` 中记录 `ignore` 列表。

## 内网粘贴和应用

1. 在空目录保存完整的 `00-index.txt`，使用 UTF-8 无 BOM、LF、一个末尾换行。在该目录执行下方校验，把 `TRUSTED` 替换成可信渠道收到的 64 位十六进制索引摘要。确认匹配后再运行索引。
2. 在同一目录创建 `inbox.txt`。按编号递增逐片粘贴完整文本，每片从行首的 `MRP-DELTA-1` 开始，保留原换行，片间恰好一个换行，禁止附加空行、硬换行和重复片。也可按原名分别保存各片，此时不可再放 `inbox.txt`。分片接收允许 CRLF 和最后缺一个换行，按规范 LF 核对。不要把数据粘贴到 shell。
3. 将干净基线副本放在与接收目录分离的位置。将下方 `OLD` 和 `NEW` 换成绝对路径。新目录的父目录须已存在，目录本身须不存在。基线须与发送端导出的完整 production 子树一致，不能混入 .git、虚拟环境、缓存、历史记录、额外网页产物或本地修改。旧的精选离线包可能不满足此条件。不要删除本地文件来强行通过。

```bash
set -eu
TRUSTED='替换为可信索引摘要'
python3 -B -I -c 'import hashlib, pathlib, sys
h = hashlib.sha256(pathlib.Path("00-index.txt").read_bytes()).hexdigest()
print(h)
sys.exit(0 if h == sys.argv[1] else "index hash mismatch")' "$TRUSTED"
OLD=/srv/mrp/production-85ff83a
NEW=/srv/mrp/production-new
python3 -B -I 00-index.txt check
python3 -B -I 00-index.txt verify-base "$OLD"
python3 -B -I 00-index.txt apply "$OLD" "$NEW"
python3 -B -I 00-index.txt verify-target "$NEW"
python3 -B -I 00-index.txt verify-base "$OLD"
```

`check` 在临时文件中按序拼接并核对各片、整包、清单及变化文件。若需留存拼接后的 XZ，在接收目录执行下列命令。此后可在子命令前加 `--bundle delta.xz` 使用留存的整包，仍需原可信索引。

```bash
python3 -B -I 00-index.txt join delta.xz
python3 -B -I 00-index.txt --bundle delta.xz check
```

`apply` 先核对基线，再在新目录的同级临时目录重建整棵目标树，逐文件检查后再次核对基线，最后改名发布到新路径。删除项仅从新目录省略。空间需覆盖新树和临时压缩包。若校验失败，保留原目录，在独立空目录修复传输或重新准备正确的基线后重试。请确保输入和输出的父目录可信，操作期间没有其他进程修改这些路径。

## 回滚和边界

保留干净基线、索引和分片。若未切换使用路径，继续使用原目录即可。若已切换，先用 `verify-base` 核对保留的原目录，再按现场变更流程切回该目录。保留新目录以便排查。工具不切换服务、不修改挂载、不迁移用户数据，也不回滚数据库或生成未提交的构建产物。

只处理普通文件和 Git 可执行位。符号链接、子模块、不安全或存在大小写及规范化别名的路径会被拒绝。检查覆盖完整文件集合、内容和 Git 模式，无法仅凭相同的文件树辨别两个内容相同的提交，须对照索引中的提交号。Git LFS 指针按提交中的字节原样处理。源码一致性不代表现场运行验收。
