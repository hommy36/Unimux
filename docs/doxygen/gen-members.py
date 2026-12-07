#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从 doxygen 产物里聚合“函数速览”数据。

输入(都在 <api> 下):
    functions_func*.html      类成员函数字母索引,带完整签名与所属类链接
    search/functions_*.js     函数搜索索引,补命名空间里的自由函数
输出:
    <api>/ux-members.js       首页与模块页“函数速览”用

索引项形如:
    ['key', ['name', ['../page.html#anchor', 1, 'unimux::a::B::name(args) noexcept'], ...]]
这里把名字、参数、所属类(或命名空间)、成员锚点拆出来,按模块分组。
"""

import argparse
import ast
import glob
import html
import json
import os
import re
import sys

MODULE_ORDER = ["core", "algorithm", "pal", "device", "module", "system"]

OWNER_RE = re.compile(r"^unimux::([A-Za-z_]\w*)")
PAGE_RE = re.compile(r"^(?:class|struct|union|interface|namespace|file)?unimux_1_1([A-Za-z0-9]+)")
LI_RE = re.compile(r"<li>(.*?)&#160;:&#160;(.*?)</li>", re.S)
LINK_RE = re.compile(r'<a class="el" href="([^"]+)">([^<]*)</a>')


def depth0_parens(text):
    """所有不在模板实参里的左括号位置。"""
    found = []
    depth = 0
    for index, char in enumerate(text):
        if char == "<":
            depth += 1
        elif char == ">" and depth > 0:
            depth -= 1
        elif char == "(" and depth == 0:
            found.append(index)
    return found


def split_signature(sig):
    """把 "name(args) 限定词" 拆成 (name, args);operator() 的名字自带括号。"""
    parens = depth0_parens(sig)
    if not parens:
        return sig.strip(), ""
    head = sig[: parens[0]]
    if head.endswith("operator") and len(parens) > 1:
        return sig[: parens[1]].strip(), sig[parens[1]:].strip()
    if head.endswith("operator"):
        return sig.strip(), ""
    return head.strip(), sig[parens[0]:].strip()


def split_text(name, text):
    """搜索索引给的限定名拆成 (owner, args);text 可能只有作用域。"""
    text = html.unescape(text or "").strip()
    parens = depth0_parens(text)
    cut = parens[0] if parens else -1
    head = text[:cut] if cut >= 0 else text
    tail = text[cut:] if cut >= 0 else ""
    for index, candidate in enumerate((name, name.split("(")[0])):
        suffix = "::" + candidate
        if not head.endswith(suffix):
            continue
        owner = head[: -len(suffix)].strip()
        if index == 0:
            args = tail
        else:
            args = text[len(head) + (len(name) - len(candidate)):]
        return owner, args.strip()
    return head.strip(), tail.strip()


def module_of(owner, page):
    match = OWNER_RE.match(owner)
    if match:
        return match.group(1)
    match = PAGE_RE.match(page)
    if match:
        return match.group(1)
    return None


def read_index_pages(api_dir):
    """类成员函数索引:每条 <li> 是 "签名 : 所属类, 所属类, ..."。"""
    entries = []
    for path in sorted(glob.glob(os.path.join(api_dir, "functions_func*.html"))):
        with open(path, "r", encoding="utf-8") as handle:
            raw = handle.read()
        for match in LI_RE.finditer(raw):
            name, args = split_signature(html.unescape(match.group(1)).strip())
            for link in LINK_RE.finditer(match.group(2)):
                url = link.group(1).strip()
                owner = html.unescape(link.group(2)).strip()
                entries.append((name, args, owner, url))
    return entries


def load_shard(path):
    with open(path, "r", encoding="utf-8") as handle:
        raw = handle.read().strip()
    raw = re.sub(r"^var\s+searchData\s*=\s*", "", raw)
    raw = raw.rstrip().rstrip(";")
    return ast.literal_eval(raw)


def read_search_shards(search_dir):
    entries = []
    for path in sorted(glob.glob(os.path.join(search_dir, "functions_*.js"))):
        for entry in load_shard(path):
            if len(entry) < 2 or not isinstance(entry[1], list) or not entry[1]:
                continue
            name = html.unescape(entry[1][0])
            for target in entry[1][1:]:
                if not isinstance(target, (list, tuple)) or len(target) < 3:
                    continue
                url = str(target[0]).replace("../", "", 1)
                owner, args = split_text(name, str(target[2]))
                entries.append((name, args, owner, url))
    return entries


CELL_RE = re.compile(r'<td class="memItemRight">(.*?)</td>', re.S)
TAG_RE = re.compile(r"<[^>]+>")


def cell_text(cell):
    return re.sub(r"\s+", " ", html.unescape(TAG_RE.sub("", cell))).strip()


def enrich_args(api_dir, entries):
    """搜索索引只给作用域的条目(命名空间自由函数),回填成员声明表里的参数列表。"""
    pending = {}
    for position, (name, args, owner, url) in enumerate(entries):
        if args:
            continue
        page, _, anchor = url.partition("#")
        if anchor:
            pending.setdefault(page, []).append((position, name, anchor))
    if not pending:
        return entries, 0

    result = list(entries)
    filled = 0
    for page, wants in pending.items():
        path = os.path.join(api_dir, page)
        if not os.path.isfile(path):
            continue
        with open(path, "r", encoding="utf-8") as handle:
            raw = handle.read()
        cells = CELL_RE.findall(raw)
        for position, name, anchor in wants:
            needle = 'href="#' + anchor + '"' 
            for cell in cells:
                if needle not in cell:
                    continue
                sig_name, sig_args = split_signature(cell_text(cell))
                if sig_name != name and not sig_name.endswith("::" + name):
                    continue
                if not sig_args or sig_args.count("(") != sig_args.count(")"):
                    continue
                old = result[position]
                result[position] = (old[0], sig_args, old[2], old[3])
                filled += 1
                break
    return result, filled


def collect(api_dir):
    from_index = read_index_pages(api_dir)
    covered = {url for _, _, _, url in from_index}
    from_search = [item for item in read_search_shards(os.path.join(api_dir, "search")) if item[3] not in covered]
    entries, filled = enrich_args(api_dir, from_index + from_search)

    modules = {}
    seen = set()
    skipped = 0
    for name, args, owner, url in entries:
        page = url.split("#", 1)[0]
        module = module_of(owner, page)
        if not module:
            skipped += 1
            continue
        key = (url, name, args)
        if key in seen:
            continue
        seen.add(key)
        bucket = modules.setdefault(module, {})
        label = owner or page
        group = bucket.setdefault(label, {"owner": label, "page": page, "items": []})
        group["items"].append([name, args, url])
    return modules, skipped, len(from_index), len(from_search), filled


def build(modules):
    order = [m for m in MODULE_ORDER if m in modules]
    order += sorted(m for m in modules if m not in MODULE_ORDER)
    out = {}
    for module in order:
        groups = sorted(modules[module].values(), key=lambda g: g["owner"])
        for group in groups:
            group["items"].sort(key=lambda item: (item[0], item[1]))
        out[module] = {
            "count": sum(len(g["items"]) for g in groups),
            "groups": groups,
        }
    return {"order": order, "modules": out}


def verify(api_dir, data):
    """逐条核对页面文件与锚点都在产物里,返回 (缺页面, 缺锚点) 的 url 列表。"""
    cache = {}
    missing_page = []
    missing_anchor = []
    for module in data["order"]:
        for group in data["modules"][module]["groups"]:
            for _name, _args, url in group["items"]:
                page, _, anchor = url.partition("#")
                if page not in cache:
                    path = os.path.join(api_dir, page)
                    if os.path.isfile(path):
                        with open(path, "r", encoding="utf-8") as handle:
                            cache[page] = handle.read()
                    else:
                        cache[page] = None
                raw = cache[page]
                if raw is None:
                    missing_page.append(url)
                elif anchor and ('id="' + anchor + '"') not in raw and ('name="' + anchor + '"') not in raw:
                    missing_anchor.append(url)
    return missing_page, missing_anchor


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--api-dir", required=True)
    parser.add_argument("--out")
    parser.add_argument("--stats", action="store_true")
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()

    modules, skipped, index_count, search_only, filled = collect(args.api_dir)
    data = build(modules)

    if args.verify:
        missing_page, missing_anchor = verify(args.api_dir, data)
        print("verify: missing-page=%d missing-anchor=%d" % (len(missing_page), len(missing_anchor)))
        for url in (missing_page + missing_anchor)[:20]:
            print("    " + url)
        if missing_page or missing_anchor:
            return 1

    if args.stats:
        total = sum(m["count"] for m in data["modules"].values())
        print("from index pages=%d, search-only=%d, args-filled=%d, skipped=%d" % (index_count, search_only, filled, skipped))
        print("total=%d modules=%s" % (total, ", ".join(data["order"])))
        noargs = []
        for module in data["order"]:
            for group in data["modules"][module]["groups"]:
                for item in group["items"]:
                    if not item[1]:
                        noargs.append((module, group["owner"], item[0], item[2]))
        print("no-args entries=%d" % len(noargs))
        for module, owner, name, url in noargs[:25]:
            print("    %-10s %-40s %-22s %s" % (module, owner, name, url))
        for module in data["order"]:
            info = data["modules"][module]
            print("  %-10s functions=%-5d groups=%d" % (module, info["count"], len(info["groups"])))

    if args.out:
        payload = json.dumps(data, ensure_ascii=False, separators=(",", ":"))
        with open(args.out, "w", encoding="utf-8", newline="\n") as handle:
            handle.write("/* 由 docs/doxygen/gen-members.py 从 doxygen 产物生成,请勿手改。 */\n")
            handle.write("var UNIMUX_MEMBERS=" + payload + ";\n")
        print("wrote %s (%d bytes)" % (args.out, len(payload)))

    return 0


if __name__ == "__main__":
    sys.exit(main())
