# packaging — vendor-style MBN images for `apps` and `qdsp`

Offline pipeline that turns a linked Rust ELF32 into the exact image container
the BG95-M3 (MDM9205) boot chain loads, validates it against the SBL1 rules,
and documents the deployment path. **Nothing here touches the modem: no tty,
no DIAG, no lease, no EDL, no flash.**

```
custom_firmware/packaging/
  mbn.py       ELF32 parser/writer for the vendor MBN form (library)
  mkimage.py   CLI: ELF -> .mbn + manifest, and --selftest
  validate.py  structural validator (exit != 0 on failure)
  layout.py    MIBIB partition geometry + rawprogram XML generator
  build.sh     selftest + package the built A7/DSP ELFs + validate
  deploy.md    artifact flow, flash procedure, caveats, checklist
  out/         generated (gitignored)
```

## 1. Usage

```sh
cd custom_firmware/packaging

./build.sh                       # selftest, then package any built ELF
A7_ELF=/path/to/elf DSP_ELF=/path/to/elf ./build.sh   # explicit override
python3 mkimage.py --selftest    # only the stock round-trip

# package one image by hand (workspace target-dir)
python3 mkimage.py \
    --elf ../target/armv7a-none-eabi/release/bg95-a7 \
    --out out/apps.mbn --machine arm \
    --image-base 0x81300000 --entry auto --sign none

python3 validate.py out/apps.mbn
python3 validate.py --json out/apps.mbn

python3 layout.py                            # 25-partition table
python3 layout.py rawprogram --out out/rawprogram_apps_qdsp.xml \
    --image apps=apps.mbn --image qdsp=qdsp6sw.mbn
```

`mkimage.py --help` lists the rest: `--template`, `--cert-from`, `--rebase`,
`--patch ADDR=HEX`, `--image-id`, `--info-vaddr`, `--flags`, `--entry`,
`--normalized-elf`.

### Where `build.sh` looks for the ELFs

First existing file wins; the chosen path is printed as
`using ELF: … (<source>)`:

| # | path | source label |
|---|---|---|
| 1 | `$A7_ELF` / `$DSP_ELF` | explicit override |
| 2 | `../target/<triple>/release/<bin>` | workspace `target-dir` |
| 3 | `../<crate>/target/<triple>/release/<bin>` | crate `target-dir` |
| 4 | `$CARGO_TARGET_DIR/<triple>/release/<bin>` | `CARGO_TARGET_DIR` |

`custom_firmware/.cargo/config.toml` sets `target-dir = "target"`, so a normal
workspace build lands in `custom_firmware/target/…` (form 2). A relative
`CARGO_TARGET_DIR` is resolved against `custom_firmware/`. If none exists,
`build.sh` prints `[not built yet]` plus every path it tried and still passes
the selftest.

## 2. What the vendor MBN actually is

The stock `.mbn` files are raw ELF32 with Qualcomm program-header conventions;
the ELF header is at file offset 0 (no 512-byte wrapper). Verified byte for
byte against `BG95M3LAR02A04_01.003.01.003/update/{apps,qdsp6sw}.mbn`.

```
offset      content
0x0000      ELF32 header (52 B, e_type=2, e_machine=40|164, e_shnum=0)
0x0034      program headers, 32 B each, e_phnum = 2 + N_load
              ph[0]  PT_NULL  p_offset=0      p_filesz=52+32*phnum
              ph[1]  PT_NULL  p_offset=0x1000 the info block
              ph[2..] PT_LOAD  the real segments, packed in PHDR order
0x0134...   zero fill to 0x1000
0x1000      info block:
              +0x000  42 x u32 MBN header (0xA8)
              +0x0A8  one 48-byte SHA-384 slot per PROGRAM HEADER:
                        slot[0] = SHA-384(ELF header + PHDR table)
                        slot[1] = zero (it cannot hash itself)
                        slot[i] = SHA-384(segment bytes) or zero if empty
              +0x0A8+0x30*phnum
                      cert blob: ECDSA-P384/SHA-384 signature over
                      (MBN header || hash table), then the X.509 chain
              ...     0xFF fill up to p_filesz
0x1000+p_filesz(+pad)  LOAD segments, each at its p_offset
EOF         at the end of the last non-empty segment
```

Sizing and packing rules, reproduced exactly by `mbn.py`:

```
p_filesz(ph[1]) = align_up(0xA8 + 0x30*phnum + len(cert), 16) + 0x1000
p_memsz(ph[1])  = align_up(p_filesz, 0x1000)
off[first LOAD] = align_up(0x1000 + p_filesz(ph[1]), 0x1000)
off[i]          = align_up(end[i-1], min(p_align[i], 0x1000))
file size       = end of the last segment with p_filesz > 0
```

### Corrections to the workstream brief (evidence, not opinion)

1. **The hash table is per program header, not per loadable segment.** Every
   stock image has `0x30 * e_phnum` bytes of slots starting at `+0xA8`, with
   slot 0 = SHA-384 of the ELF header block and slot 1 = zero. The round-trip
   is byte-identical only with this layout. A table built from LOAD segments
   alone would be two slots short and would misplace every slot after an empty
   segment (apps ph[4]/ph[7], qdsp ph[12]/ph[13]/ph[18]).
2. **`work/extract/apps.mbn` and `work/extract/qdsp6sw.mbn` are directories**,
   not files: they are `work/tools/mbn_extract.py` output (normalized ELF plus
   per-segment blobs). The vendor files used for the byte comparison are
   `BG95M3LAR02A04_01.003.01.003/update/apps.mbn` and
   `.../update/qdsp6sw.mbn`.
3. **The "(3328, 3328)" pairs in the brief are sizes, not start sectors.**
   `qdsp_paging` is 3328 sectors *starting at sector 6784*; `qdsp` 5888 at
   10112; `qdsp_tiny` 2048 at 16000; `apps` 2240 at 19072; `dam_app` 704 at
   29056. `layout.py` computes the real starts and asserts that the 25
   partitions add up to 32768 sectors.
4. `e_shentsize` is 40 in the stock files even with `e_shnum = 0`; the writer
   preserves it and forces `e_shoff/e_shnum/e_shstrndx` to 0. Sections are
   dropped, as the brief says.

### Writer policy

* `--sign none` (default) writes the hash table and a zero 0x30-byte cert slot,
  with the signature/cert metadata words (`0x18/0x1C/0x20/0x24`) zeroed.
* `--sign stock-cert` copies the cert blob of a stock image. It does **not**
  re-sign: we do not hold the SecTools private key. If the segments changed,
  the validator reports `signature=invalid` (a warning, not fatal).
* `--template stock.mbn` preserves the opaque vendor header words
  (`0x38..0x48` image-id words, plus `0x18/0x20` signature pointers when
  `--sign stock-cert`) and the vendor high `p_flags` bits. The writer
  recomputes offsets, sizes, PHDR flags, the header hash and every segment
  hash, then fails if the derived layout differs from the template.
* The vendor `p_type` convention is **1 (`PT_LOAD`)**; the writer always emits
  1. `--normalized-elf` exists only to read a `work/tools/normalize_elf.py`
  image (which rewrites every non-null `p_type` to 2) and still re-emits 1;
  it is never used by `build.sh` and is recorded as `source_normalized`.
  Non-`PT_LOAD` program headers (`PT_ARM_EXIDX`, `PT_NOTE`,
  `PT_GNU_EH_FRAME`, ...) are dropped and listed in the manifest under
  `ignored_segments`. A `no_std`/`panic=abort` image does not need them; SBL1
  loads only `PT_LOAD` in any case.
* `--rebase` only shifts the ELF/PHDR addresses. It does **not** relocate
  instructions: the image must be linked for the new base or be PC-relative.
* `e_flags` defaults: `0x05000002` for `arm`, `0x67` for `hexagon`;
  `e_machine` 40 / 164; `e_type` 2; `--entry auto` keeps the ELF entry.

## 3. Selftest

`python3 mkimage.py --selftest` (also the first half of `./build.sh`):

1. parses each stock image, rebuilds it from its own segments, and compares
   every byte;
2. validates the rebuild and verifies the stock ECDSA-P384 signature over
   (MBN header || hash table) with the first certificate in the blob;
3. rebuilds a second time and compares (idempotency);
4. builds a fresh **unsigned** image from the same segments and validates it;
5. negative tests: a flipped segment byte, `e_entry = 0`, and `ph[0].p_type = 1`
   must each be rejected by the validator.

Cross-check (one-off, not in `build.sh` because it reads `work/extract/`):
`--normalized-elf` on `work/extract/{apps,qdsp6sw}.elf` produces output
byte-identical to the unsigned build from the vendor `.mbn`. That is the
regression test for the `p_type` convention: a normalized input (`p_type=2`)
is accepted only with the flag and is still emitted as `p_type=1`.

Actual output (2026-11-30):

```
[arm] apps.mbn
  source BG95M3LAR02A04_01.003.01.003/update/apps.mbn (3574492 B, 8 PHDRs)
    table: 8 slots x 0x30, cert blob 2139 B, ph[1] filesz 0x1a90
    rebuild 3574492 B: byte-identical PASS
    header: sizes+hash+ids derived; carried opaque words 0x18, 0x20, 0x38, 0x3c, 0x40, 0x44, 0x48
    validate: PASS (23 pass / 0 fail), signature=valid
    idempotent rebuild: PASS
  => PASS

[hexagon] qdsp6sw.mbn
  source BG95M3LAR02A04_01.003.01.003/update/qdsp6sw.mbn (11373459 B, 19 PHDRs)
    table: 19 slots x 0x30, cert blob 2138 B, ph[1] filesz 0x1ca0
    rebuild 11373459 B: byte-identical PASS
    header: sizes+hash+ids derived; carried opaque words 0x18, 0x20, 0x38, 0x3c, 0x40, 0x44, 0x48
    validate: PASS (24 pass / 0 fail), signature=valid
    idempotent rebuild: PASS
  => PASS

[unsigned] fresh dev image from the stock segments (not written to NAND)
    unsigned apps.mbn: 3574492 B, cert slot 48 B, validate PASS, signature=none
    unsigned qdsp6sw.mbn: 11373459 B, cert slot 48 B, validate PASS, signature=none
  => PASS

[negative] validator must reject broken images
    corrupt segment byte -> validator rejects: PASS
    entry=0 -> validator rejects: PASS
    ph[0] p_type!=0 -> validator rejects: PASS
  => PASS

SELFTEST: PASS
```

A handful of vendor fields is carried, not derived: 7 of the 42 header words
(`carried opaque words`, listed per image) and the stock cert blob. Offsets,
sizes, PHDR flags, the header hash and every segment hash are recomputed, and
the byte compare still passes. That is the strongest statement this repo can
make offline: the container layout, the packing rule and the hashes are fully
understood; the signature-covered vendor fields are preserved, not guessed.

## 4. Validator checks

Fatal unless noted:

| check | rule |
|---|---|
| `elf32-le`, `e_type` | ELF32 LE, `e_type = 2` |
| `e_machine`, `e_flags` | 40/`0x05000002`, 164/`0x67` |
| `ph0-self-describing` | `PT_NULL`, `p_offset = 0`, `p_filesz = 52+32*phnum` |
| `ph1-metadata` | `PT_NULL`, `p_offset = 0x1000`, big enough for header+table |
| `ph1-standard-layout` | slot 0 equals SHA-384 of the header block |
| `hash[0]`, `hash[1]`, `segment-hashes` | recomputed and compared |
| `entry-in-load`, `entry-executable` | entry inside an X `PT_LOAD` |
| `entry-4byte` | Hexagon entry is 4-byte aligned |
| `no-overlap` | `[vaddr, vaddr+memsz)` ranges disjoint |
| `load-p_type` | every loadable segment is `p_type = 1` |
| `file-end` | file ends exactly at the last non-empty segment |
| `fits-partition` | `size <= apps` 4 587 520 B / `qdsp` 12 058 624 B |
| `signature` | ECDSA-P384/SHA-384 over header+table (warning) |
| `ph1-padding` | bytes after the cert blob are `0xFF` (warning) |

## 5. Notes / limits

* `tz.mbn` and `cmnlib.mbn` use a **different** info-block layout (wider header,
  table base `+0x1E0`); the parser flags them `ph1-standard-layout = false` and
  the writer refuses to repack them. Out of scope: we only replace `apps` and
  `qdsp`.
* The `multi_image` MULT block (`apps`-side manifest with 7 SHA-384 entries) is
  **not** regenerated: the mapping of its hashes to partitions is unknown
  (`reports/05_boot_chain_secure_boot.md` §3.2). See `deploy.md` — this is an
  open risk for a real flash, not a packaging bug.
* No flash write path exists in this directory, by design.
