合并源码增量包：d788cc1 -> 365f7cd（不含 dist/）

适用前提：内网 production 已应用过 delta-31d05f8-to-d788cc1-src（两片包），代码处于提交 d788cc12618a2228112ba0df4795c18d675a68ec。
本包覆盖 12-30 15:04 起的第一批未应用改动（0505f5c / 4f553be site36 工位审计与双车补料）直到当前最新 365f7cd，一次性打完。

使用（Python 3.9+ 标准库）：
1. 校验分片：shasum -a 256 -c SHA256SUMS（或 sha256sum -c SHA256SUMS）
2. 确认 00-index.txt 的 SHA-256 = a065d3b3d8aead48632c0ba277d6ded48aaf2bde76ba11f05d53a3627416c5be  00-index.txt
3. python3 -I 00-index.txt check
4. python3 -I 00-index.txt verify-base /path/to/production
5. python3 -I 00-index.txt apply /path/to/production /path/to/new-production   （new-production 必须不存在，原目录保留回滚）
6. python3 -I 00-index.txt verify-target /path/to/new-production
