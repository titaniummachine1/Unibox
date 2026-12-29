# LZMA decoder

Vendored from the official 7-Zip LZMA SDK 25.01 C sources:
https://www.7-zip.org/a/lzma2501.7z

SHA-256: `CBC3BABD589D971E45971D787FF100BE8AAA5EAB15B2694497EC3E447009E1F2`

Files: `LzmaDec.c`, `LzmaDec.h`, `7zTypes.h`, `Compiler.h`, `Precomp.h`.

The decoder is public domain (Igor Pavlov). Only the raw LZMA1 decoder is compiled;
archive, encoder, threading and external-library support are not included.
Compiled as C without the project precompiled header.
