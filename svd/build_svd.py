#!/usr/bin/env python3
"""Build CMSIS-SVD files for the three BG95/MDM9205 cores from svd/specs/*.yaml.

  svd/specs/a7/*.yaml    -> svd/apss_a7.svd     (Cortex-A7 "apps" / MP world)
  svd/specs/mss/*.yaml   -> svd/mss_hexagon.svd (Hexagon modem PD, QuRT VA space)
  svd/specs/rpm/*.yaml   -> svd/rpm.svd         (Cortex-M3 RPM)

The YAML schema is documented in svd/SPEC_SCHEMA.md.  Nothing is defaulted
that carries a hardware meaning: addresses, sizes, offsets and fields come
only from the YAML, and every register must carry a `confidence` and an
`evidence` string (see validate()).

Usage: python3 svd/build_svd.py [--verbose]
"""
import glob, os, sys, textwrap
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SPECS = os.path.join(HERE, "specs")

CORES = [
    ("a7",  "apss_a7.svd",     "BG95-M3 / MDM9205 APSS (Cortex-A7) peripheral view",
     "APSS A7 physical map (identity-mapped, see reports/17 §2)"),
    ("mss", "mss_hexagon.svd", "BG95-M3 / MDM9205 MSS (Hexagon QDSP6v67) peripheral view",
     "MSS window mapped at DSP VA 0xEC000000 (QuRT DAL fixed-VA table)"),
    ("rpm", "rpm.svd",         "BG95-M3 / MDM9205 RPM (Cortex-M3) peripheral view",
     "RPM view: code 0x200000, data 0x290000, message RAM 0x60000"),
]

# peripherals that are aliases/duplicates of another core's block are skipped
SKIP_IF_PRESENT = {"mss": set(), "a7": set(), "rpm": set()}

SKIPPED_IRQS = []  # (core, peripheral, name, value) with value > 255


ACCESS = {"r": "read-only", "w": "write-only", "rw": "read-write",
          "wo": "write-only", "ro": "read-only"}

# Rust keywords that can collide with SVD identifiers.  svd2rust converts
# register/field names itself, but enumeratedValue names are emitted verbatim
# (PascalCase), so a GIC "Self" enum becomes `TargetListFilter::Self` and fails
# to compile.  Suffix them instead of failing the whole PAC.
RUST_KEYWORDS = {
    "as", "break", "const", "continue", "crate", "dyn", "else", "enum",
    "extern", "false", "fn", "for", "if", "impl", "in", "let", "loop",
    "match", "mod", "move", "mut", "pub", "ref", "return", "self", "Self",
    "static", "struct", "super", "trait", "true", "type", "unsafe", "use",
    "where", "while", "async", "await", "try", "union", "abstract", "become",
    "box", "do", "final", "macro", "override", "priv", "typeof", "unsized",
    "virtual", "yield",
}


def _pascal(name):
    """Approximate svd2rust's PascalCase for enumeratedValue names (SELF -> Self)."""
    out = []
    for part in str(name).replace("-", "_").split("_"):
        part = "".join(c for c in part if c.isalnum())
        if part:
            out.append(part[0].upper() + part[1:].lower())
    return "".join(out)


def rust_safe(name):
    """Return `name` as a valid Rust identifier fragment.

    Checks both the literal and the PascalCase form, because svd2rust converts
    `SELF` to `Self` (a keyword) and the error only appears at compile time.
    """
    if name in RUST_KEYWORDS or _pascal(name) in RUST_KEYWORDS:
        return name + "_v"
    return name


def esc(s):
    return (str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))


def wrap(s, indent, width=96):
    return textwrap.fill(str(s), width=width, initial_indent=indent,
                         subsequent_indent=indent)


def load_specs(core):
    out = []
    for f in sorted(glob.glob(os.path.join(SPECS, core, "*.yaml"))):
        with open(f) as fh:
            d = yaml.safe_load(fh)
        if not d:
            continue
        d["_file"] = os.path.relpath(f, HERE)
        out.extend(expand_instances(d))
    return out


def validate(spec, errors):
    f = spec.get("_file", "?")
    for k in ("peripheral", "core", "base", "size", "confidence", "evidence"):
        if k not in spec:
            errors.append("%s: missing key %r" % (f, k))
            return
    if spec["confidence"] not in ("high", "medium", "low"):
        errors.append("%s: bad confidence %r" % (f, spec["confidence"]))
    if not spec["evidence"]:
        errors.append("%s: empty evidence" % f)
    seen = set()
    for r in spec.get("registers") or []:
        rn = r.get("name", "")
        if not rn:
            errors.append("%s: register without name" % f)
        if rn in seen:
            errors.append("%s: duplicate register %s" % (f, rn))
        seen.add(rn)
        if "offset" not in r:
            errors.append("%s: register %s has no offset" % (f, rn))
            continue
        if r.get("confidence") not in ("high", "medium", "low"):
            errors.append("%s: register %s has no valid confidence" % (f, rn))
        if not r.get("evidence") and not spec["evidence"]:
            errors.append("%s: register %s has no evidence" % (f, rn))
        dim = r.get("dim", 1)
        inc = r.get("dimIncrement", 0)
        nbytes = r.get("size", 32) // 8
        if dim > 1 and inc == 0:
            errors.append("%s: register %s has dim>1 but no dimIncrement" % (f, rn))
        last = r["offset"] + (dim - 1) * inc + nbytes
        if last > spec["size"]:
            errors.append("%s: register %s ends at 0x%x > block size 0x%x"
                          % (f, rn, last, spec["size"]))
        if r["offset"] % nbytes:
            errors.append("%s: register %s offset 0x%x not aligned to %d bytes"
                          % (f, rn, r["offset"], nbytes))
    for inst in spec.get("instances") or []:
        for k in ("name", "base"):
            if k not in inst:
                errors.append("%s: instance missing %r" % (f, k))
    # peripheral must not collide with another one in the same core
    return


def expand_instances(spec):
    """A spec with `instances:` is emitted once per instance (same registers)."""
    insts = spec.get("instances")
    if not insts:
        return [spec]
    out = []
    only = spec.get("interrupts_on")
    for inst in insts:
        s = dict(spec)
        s.pop("instances")
        if only and inst["name"] != only:
            s.pop("interrupts", None)
        s["peripheral"] = inst["name"]
        s["base"] = inst["base"]
        s["size"] = inst.get("size", spec["size"])
        if inst.get("description"):
            s["description"] = inst["description"] + " " + spec.get("description", "")
        out.append(s)
    return out


def emit_register(r, spec, out, ind="        "):
    dim = r.get("dim", 1)
    inc = r.get("dimIncrement", 0)
    size = r.get("size", 32)
    acc = ACCESS[r.get("access", "rw")]
    out.append('%s<register>' % ind)
    rname = r["name"]
    if dim > 1 and "%s" not in rname:
        rname += "%s"          # CMSIS-SVD array form (svd2rust requires it)
    out.append('%s  <name>%s</name>' % (ind, rust_safe(rname)))
    if dim > 1:
        out.append('%s  <dim>%d</dim>' % (ind, dim))
        out.append('%s  <dimIncrement>0x%X</dimIncrement>' % (ind, inc))
        out.append('%s  <dimIndex>0-%d</dimIndex>' % (ind, dim - 1))
    out.append('%s  <description>%s</description>' % (ind, esc(r.get("description", r["name"]))))
    if r.get("alternate"):
        out.append('%s  <alternateRegister>%s</alternateRegister>' % (ind, r["alternate"]))
    out.append('%s  <addressOffset>0x%X</addressOffset>' % (ind, r["offset"]))
    out.append('%s  <size>%d</size>' % (ind, size))
    out.append('%s  <access>%s</access>' % (ind, acc))
    if "reset" in r:
        out.append('%s  <resetValue>0x%X</resetValue>' % (ind, r["reset"]))
    if r.get("fields"):
        out.append('%s  <fields>' % ind)
        for fl in r["fields"]:
            out.append('%s    <field>' % ind)
            out.append('%s      <name>%s</name>' % (ind, rust_safe(fl["name"])))
            out.append('%s      <description>%s</description>'
                       % (ind, esc(fl.get("description", fl["name"]))))
            out.append('%s      <bitOffset>%d</bitOffset>' % (ind, fl["bitOffset"]))
            out.append('%s      <bitWidth>%d</bitWidth>' % (ind, fl["bitWidth"]))
            if fl.get("values"):
                out.append('%s      <enumeratedValues>' % ind)
                for v in fl["values"]:
                    out.append('%s        <enumeratedValue>' % ind)
                    out.append('%s          <name>%s</name>' % (ind, rust_safe(v["name"])))
                    out.append('%s          <description>%s</description>'
                               % (ind, esc(v.get("description", v["name"]))))
                    out.append('%s          <value>%d</value>' % (ind, v["value"]))
                    out.append('%s        </enumeratedValue>' % ind)
                out.append('%s      </enumeratedValues>' % ind)
            out.append('%s    </field>' % ind)
        out.append('%s  </fields>' % ind)
    out.append('%s</register>' % ind)


def emit(spec, out):
    p = spec
    out.append('    <peripheral>')
    out.append('      <name>%s</name>' % p["peripheral"])
    desc = textwrap.fill(str(p.get("description", p["peripheral"])), width=96,
                         initial_indent="      ", subsequent_indent="      ")
    out.append('      <description>%s</description>' % esc(desc))
    out.append('      <groupName>%s</groupName>' % p.get("group", "PERIPH"))
    out.append('      <baseAddress>0x%X</baseAddress>' % p["base"])
    out.append('      <size>0x%X</size>' % p["size"])
    out.append('      <addressBlock>')
    out.append('        <offset>0</offset>')
    out.append('        <size>0x%X</size>' % p["size"])
    out.append('        <usage>registers</usage>')
    out.append('      </addressBlock>')
    for irq in p.get("interrupts") or []:
        # svd2rust encodes interrupt numbers as u8; the A7's GIC SPIs go to 281.
        # Keep the full map in the YAML (source of truth) and in the side CSV;
        # emit only 0..255 into the SVD so the PAC stays buildable.
        if not (0 <= int(irq["value"]) <= 255):
            SKIPPED_IRQS.append((p.get("core", "?"), p["peripheral"],
                                 irq["name"], int(irq["value"])))
            continue
        out.append('      <interrupt>')
        out.append('        <name>%s</name>' % irq["name"])
        out.append('        <description>%s (confidence: %s)</description>'
                   % (esc(irq.get("description", irq["name"])), irq.get("confidence", "?")))
        out.append('        <value>%d</value>' % irq["value"])
        out.append('      </interrupt>')
    regs = p.get("registers") or []
    if regs:
        out.append('      <registers>')
        for r in regs:
            emit_register(r, p, out)
        out.append('      </registers>')
    out.append('    </peripheral>')


def build(core, fname, devname, note):
    specs = load_specs(core)
    if not specs:
        print("  (no specs for %s)" % core)
        return []
    errors = []
    for s in specs:
        validate(s, errors)
    # overlap check (containers/aliases may opt out with `overlap_ok: true`)
    spans = sorted((s["base"], s["base"] + s["size"], s["peripheral"],
                    bool(s.get("overlap_ok"))) for s in specs)
    for a, b in zip(spans, spans[1:]):
        if b[0] < a[1] and not (b[0] == a[0] and b[1] == a[1]) \
                and not a[3] and not b[3]:
            errors.append("%s: %s [0x%x,0x%x) overlaps %s [0x%x,0x%x)"
                          % (fname, a[2], a[0], a[1], b[2], b[0], b[1]))
    if errors:
        print("VALIDATION ERRORS for %s:" % fname)
        for e in errors:
            print("  -", e)
        sys.exit(1)
    out = []
    out.append('<?xml version="1.0" encoding="utf-8"?>')
    out.append('<!-- GENERATED by svd/build_svd.py from svd/specs/%s/*.yaml — do not edit. -->' % core)
    out.append('<!-- %s -->' % note)
    out.append('<!-- %d peripherals; every register carries a confidence + evidence note in -->' % len(specs))
    out.append('<!-- its description/source spec file (svd/SPEC_SCHEMA.md). -->')
    out.append('<device schemaVersion="1.1" xmlns:xs="http://www.w3.org/2001/XMLSchema-instance" xs:noNamespaceSchemaLocation="CMSIS-SVD.xsd">')
    out.append('  <vendor>Quectel / Qualcomm</vendor>')
    out.append('  <name>%s</name>' % fname.replace(".svd", "").upper())
    out.append('  <series>MDM9205</series>')
    out.append('  <version>1.0</version>')
    out.append('  <description>%s</description>' % esc(devname))
    out.append('  <addressUnitBits>8</addressUnitBits>')
    out.append('  <width>32</width>')
    out.append('  <size>32</size>')
    out.append('  <resetValue>0x00000000</resetValue>')
    out.append('  <resetMask>0xFFFFFFFF</resetMask>')
    out.append('  <peripherals>')
    for s in sorted(specs, key=lambda x: x["base"]):
        emit(s, out)
    out.append('  </peripherals>')
    out.append('</device>')
    path = os.path.join(HERE, fname)
    with open(path, "w") as fh:
        fh.write("\n".join(out) + "\n")
    nregs = sum(len(s.get("registers") or []) for s in specs)
    nfields = sum(len(r.get("fields") or []) for s in specs for r in (s.get("registers") or []))
    print("  %-16s %2d peripherals %4d registers %4d fields  -> %s"
          % (core, len(specs), nregs, nfields, fname))
    return errors


def main():
    print("building SVDs from %s" % SPECS)
    bad = []
    for core, fname, devname, note in CORES:
        bad += build(core, fname, devname, note)
    if SKIPPED_IRQS:
        path = os.path.join(HERE, "interrupts_over_255.csv")
        with open(path, "w") as fh:
            fh.write("core,peripheral,name,value\n")
            for row in sorted(SKIPPED_IRQS):
                fh.write("%s,%s,%s,%d\n" % row)
        print("  note: %d interrupt(s) > 255 kept out of the SVD (svd2rust u8 "
              "limit) -> %s" % (len(SKIPPED_IRQS), os.path.basename(path)))
    if bad:
        sys.exit(1)


if __name__ == "__main__":
    main()
