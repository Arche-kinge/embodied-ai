
from collections import Counter, defaultdict
from hashlib import sha256
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
VAULT = next((p for p in ROOT.parents if (p / ".obsidian").is_dir()), ROOT)
NOTES = sorted(ROOT.rglob("*.md"))
FILES = [p for p in VAULT.rglob("*") if p.is_file() and
         not any(part.startswith(".") or ".backup-" in part for part in p.relative_to(VAULT).parts)]
INDEX = defaultdict(list)
for path in FILES:
    INDEX[path.name.casefold()].append(path)
    if path.suffix.lower() == ".md":
        INDEX[path.stem.casefold()].append(path)

def body(path):
    raw = path.read_text(encoding="utf-8-sig", errors="replace")
    return re.sub(r'(?ms)^ {0,3}(\x60{3,}|~{3,})[^\n]*\n.*?^ {0,3}\1[ \t]*$|<!--.*?-->|%%.*?%%|(?<!\x60)\x60+[^\n]*?\x60+', '', raw)

def resolve(source, name):
    if not name:
        return [source]
    if name.startswith(("../", "./")):
        bases = [(source.parent / name).resolve()]
        return [p for base in bases for p in (base, Path(str(base)+".md")) if p in FILES]
    leaf = name.rsplit("/", 1)[-1].casefold()
    hits = INDEX[leaf]
    if "/" in name:
        variants = (name.casefold(), name.casefold()+".md")
        hits = [p for p in hits if any(p.as_posix().casefold().endswith("/"+v) for v in variants)]
        exact = [p for p in hits if any((base / v).as_posix().casefold() == p.as_posix().casefold()
                                       for base in (ROOT, VAULT, source.parent) for v in variants)]
        return exact or hits
    nearby = [p for p in hits if p.parent == source.parent]
    return nearby or hits

def is_technical_note(path):
    parts = path.relative_to(ROOT).parts
    return len(parts) > 1 and parts[0][:2] in {f"{i:02}" for i in range(1, 13)}

def main():
    out, incoming = defaultdict(set), defaultdict(set)
    findings = defaultdict(list)
    hashes = defaultdict(list)
    for source in NOTES:
        if source.name == "知识图谱质量报告.md":
            continue
        raw = source.read_text(encoding="utf-8-sig")
        clean = body(source)
        normalized = re.sub(r'\s+', '', raw)
        if normalized:
            hashes[sha256(normalized.encode()).digest()].append(source)
        rel = source.relative_to(ROOT)
        if len(rel.parts) < 2 and source.name != "readme.md":
            findings["无模块归属"].append(str(rel))
        core = re.search(r'(?m)^type: (algorithm|knowledge|project)\s*$', raw) and is_technical_note(source)
        if core and not re.search(r'前置|依赖', clean):
            findings["核心笔记缺少前置说明"].append(str(rel))
        targets = Counter()
        for m in re.finditer(r'(?<!\\)\[\[([^]|\n]+)(?:\|[^]\n]*)?\]\]', clean):
            name, _, anchor = m[1].strip().partition("#")
            hits = resolve(source, name)
            if len(hits) != 1:
                findings["断链或歧义"].append(f"{rel} → {m[1]}（{len(hits)} 个目标）")
                continue
            dest = hits[0]
            if anchor and dest.suffix.lower() == ".md":
                dest_body = body(dest)
                pattern = (r'(?m)\^'+re.escape(anchor[1:])+r'\s*$' if anchor.startswith("^")
                           else r'(?im)^ {0,3}#{1,6}\s+'+re.escape(anchor)+r'\s*#*\s*$')
                if not re.search(pattern, dest_body):
                    findings["断链或歧义"].append(f"{rel} → {m[1]}（标题或块不存在）")
                    continue
            if dest.suffix.lower() == ".md" and dest != source:
                targets[dest] += 1
                out[source].add(dest)
                incoming[dest].add(source)
        if len(targets) > 40 or max(targets.values(), default=0) > 4:
            findings["链接密度复核"].append(str(rel))
    for p in NOTES:
        rel = str(p.relative_to(ROOT))
        if p.name == "知识图谱质量报告.md": continue
        if not out[p] and not incoming[p]:
            findings["孤立笔记"].append(rel)
        raw = p.read_text(encoding="utf-8-sig")
        if is_technical_note(p) and re.search(r'(?m)^type: (algorithm|knowledge|project)\s*$', raw):
            if not any(q.is_relative_to(ROOT) and q.relative_to(ROOT).parts[0] != p.relative_to(ROOT).parts[0] and "模块导航" not in q.stem for q in incoming[p]):
                findings["核心笔记缺少跨模块入链"].append(rel)
    for group in hashes.values():
        if len(group)>1:
            findings["重复正文"].append("；".join(str(p.relative_to(ROOT)) for p in group))
    for key in ("断链或歧义","孤立笔记","核心笔记缺少跨模块入链","链接密度复核",
                "重复正文","无模块归属","核心笔记缺少前置说明"):
        print(f"## {key}（{len(findings[key])}）\n")
        print("\n".join("- "+item for item in findings[key]) or "无")
        print()
    print(f"扫描 {len(NOTES)} 篇 Markdown，找到 {sum(map(len,out.values()))} 条去重笔记关系。")
    return int(bool(findings["断链或歧义"]))

if __name__ == "__main__":
    raise SystemExit(main())
