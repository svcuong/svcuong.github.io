"""Cập nhật số trích dẫn từ Google Scholar rồi build lại trang.

    python tools/scholar.py          (hoặc nháy đúp cap-nhat-trich-dan.bat)

- Tổng trích dẫn, h-index, i10-index, số trích dẫn theo năm -> lấy mới.
- Mỗi bài trong content/publications.json có "scholar_ids": số cited = tổng các mục Scholar đó
  (bài bị Scholar liệt kê trùng thì ghi nhiều mã để cộng dồn).
- Bài mới xuất hiện trên Scholar được tự thêm vào cuối danh sách; nên mở file kiểm tra lại
  "type" (journal | conference | chapter | other) và tên bài.
Tên bài, tác giả, nơi đăng đã sửa tay trong publications.json không bị ghi đè.
"""
import datetime as dt
import html
import json
import pathlib
import re
import subprocess
import sys
import urllib.request

ROOT = pathlib.Path(__file__).resolve().parent.parent
PUBS = ROOT / "content" / "publications.json"
UA = ("Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 "
      "(KHTML, like Gecko) Chrome/130.0 Safari/537.36")


def user_id(url):
    m = re.search(r"user=([\w-]+)", url)
    if not m:
        sys.exit("Không tìm thấy mã user trong scholar_url của publications.json")
    return m.group(1)


def fetch(uid, start):
    url = (f"https://scholar.google.com/citations?user={uid}&hl=en"
           f"&cstart={start}&pagesize=100&sortby=pubdate")
    req = urllib.request.Request(url, headers={"User-Agent": UA, "Accept-Language": "en-US,en;q=0.9"})
    with urllib.request.urlopen(req, timeout=30) as r:
        return r.read().decode("utf-8", "replace")


def text(s):
    return html.unescape(re.sub(r"<[^>]+>", "", s)).strip()


def parse(page):
    """Return (stats, per_year, rows) from one Scholar profile page."""
    stats = [int(x) for x in re.findall(r'class="gsc_rsb_std">(\d+)<', page)]
    years = [int(y) for y in re.findall(r'class="gsc_g_t"[^>]*>(\d{4})<', page)]
    per_year = dict.fromkeys(years, 0)
    # each bar: <a class="gsc_g_a" style="...;z-index:N">...<span class="gsc_g_al">V</span>
    # z-index N means the N-th year counted from the right.
    for z, v in re.findall(r'class="gsc_g_a"[^>]*z-index:(\d+)[^>]*>.*?class="gsc_g_al">(\d+)<', page, re.S):
        if years and 0 < int(z) <= len(years):
            per_year[years[-int(z)]] = int(v)
    rows = []
    for tr in re.findall(r'<tr class="gsc_a_tr">(.*?)</tr>', page, re.S):
        m = re.search(r'citation_for_view=[\w-]+:([\w-]+)"[^>]*class="gsc_a_at">(.*?)</a>', tr, re.S)
        if not m:
            continue
        grays = re.findall(r'<div class="gs_gray">(.*?)</div>', tr, re.S)
        c = re.search(r'class="gsc_a_ac[^"]*">(\d*)<', tr)
        y = re.search(r'class="gsc_a_h[^"]*">(\d{4})<', tr)
        venue = text(grays[1]) if len(grays) > 1 else ""
        rows.append({"id": m.group(1), "title": text(m.group(2)),
                     "authors": text(grays[0]) if grays else "",
                     "venue": re.sub(r",\s*\d{4}$", "", venue),
                     "cites": int(c.group(1)) if c and c.group(1) else 0,
                     "year": int(y.group(1)) if y else 0})
    return stats, per_year, rows


def guess_lang(s):
    if re.search(r"[А-Яа-яЁё]", s):
        return "ru"
    if re.search(r"[ăâđêôơưĂÂĐÊÔƠƯạ-ỹ]", s):
        return "vi"
    return "en"


def dump(data):
    """Same compact layout as the hand-written file: one publication per line."""
    head = {k: v for k, v in data.items() if k != "items"}
    lines = ["{"]
    for k, v in head.items():
        lines.append(f'  {json.dumps(k)}: {json.dumps(v, ensure_ascii=False)},')
    lines.append('  "items": [')
    lines.append(",\n".join("    " + json.dumps(p, ensure_ascii=False) for p in data["items"]))
    lines.append("  ]")
    lines.append("}")
    return "\n".join(lines) + "\n"


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    data = json.loads(PUBS.read_text(encoding="utf-8"))
    uid = user_id(data["scholar_url"])

    print("Đang tải Google Scholar ...")
    stats, per_year, rows = None, {}, []
    try:
        for start in range(0, 1000, 100):
            page = fetch(uid, start)
            s, py, r = parse(page)
            if stats is None:
                stats, per_year = s, py
            rows += r
            if len(r) < 100:
                break
    except Exception as ex:  # network error, HTTP 429 ...
        sys.exit(f"Không tải được Google Scholar ({ex}). Thử lại sau, hoặc mở trang Scholar trên trình duyệt trước.")
    if not stats or len(stats) < 6 or not rows:
        sys.exit("Google Scholar đang chặn (captcha) hoặc trang đổi cấu trúc. Chưa thay đổi gì. Thử lại sau vài giờ.")

    old_total = data["citations"]
    data["citations"], data["h_index"], data["i10_index"] = stats[0], stats[2], stats[4]
    first = min((y for y, v in per_year.items() if v), default=None)
    data["citations_per_year"] = {str(y): v for y, v in sorted(per_year.items()) if first and y >= first}
    data["updated"] = dt.date.today().isoformat()

    by_id = {r["id"]: r for r in rows}
    known = set()
    changes = []
    for p in data["items"]:
        ids = [i for i in p.get("scholar_ids", []) if i in by_id]
        known.update(p.get("scholar_ids", []))
        if not ids:
            continue
        new = sum(by_id[i]["cites"] for i in ids)
        if new != p.get("cites", 0):
            changes.append(f'  {p.get("cites", 0):>4} -> {new:<4} {p["title"][:70]}')
            p["cites"] = new

    added = []
    for r in rows:
        if r["id"] in known:
            continue
        data["items"].append({"year": r["year"], "title": r["title"], "authors": r["authors"],
                              "venue": r["venue"], "type": "other", "lang": guess_lang(r["title"]),
                              "cites": r["cites"], "scholar_ids": [r["id"]]})
        added.append(f'  + {r["title"][:80]}')

    PUBS.write_text(dump(data), encoding="utf-8", newline="\n")

    print(f"Tổng trích dẫn: {old_total} -> {data['citations']}   h-index {data['h_index']}   i10 {data['i10_index']}")
    print("Bài thay đổi số trích dẫn:" if changes else "Không bài nào đổi số trích dẫn.")
    print("\n".join(changes))
    if added:
        print("Bài MỚI được thêm (mở content/publications.json để chỉnh 'type', tên, nơi đăng):")
        print("\n".join(added))

    print("\nBuild lại trang ...")
    subprocess.run([sys.executable, str(ROOT / "tools" / "build.py")], check=True)
    print("\nXong. Kiểm tra rồi commit + push lên GitHub để cập nhật trang web.")


if __name__ == "__main__":
    main()
