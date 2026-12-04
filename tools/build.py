"""Build the bilingual personal homepage and the 'AI & Điều khiển' blog.

    pip install markdown          # một lần
    python tools/build.py         # mỗi khi sửa nội dung

Nguồn (chỉ sửa trong content/):
    content/profile.json          thông tin cá nhân; mỗi đoạn chữ ghi {"en": "...", "vi": "..."}
                                  (hoặc một chuỗi nếu dùng chung cho cả hai ngôn ngữ)
    content/publications.json     bài báo + số trích dẫn (Google Scholar)
    content/posts/YYYY-MM-DD-ten-bai.md   mỗi bài một file (thêm 'lang: en' nếu bài viết tiếng Anh)
    content/images/               ảnh cho bài viết, chèn bằng ![mô tả](images/ten-anh.png)

Kết quả (tự sinh, không sửa tay):
    index.html                    trang chủ tiếng Anh
    vi/index.html                 trang chủ tiếng Việt
    ai-control/index.html         danh sách bài
    ai-control/<ten-bai>/index.html
    ai-control/images/

Các trang cũ (post/, blog/, tutorials/, ai-data-science/ ...) không bị đụng tới.
"""
import datetime as dt
import html
import json
import pathlib
import re
import shutil
import sys

try:
    import markdown
    import markdown.extensions.toc
except ImportError:
    sys.exit("Thiếu thư viện: chạy  pip install markdown")


def _slugify_fallback(value, separator):
    """Same as slugify_unicode in Markdown >= 3.2 (older versions lack it)."""
    value = re.sub(r"[^\w\s-]", "", value).strip().lower()
    return re.sub(r"[{}\s]+".format(separator), separator, value)


_slugify_unicode = getattr(markdown.extensions.toc, "slugify_unicode", _slugify_fallback)

ROOT = pathlib.Path(__file__).resolve().parent.parent
CONTENT = ROOT / "content"
OUT_BLOG = ROOT / "ai-control"
ME = re.compile(r"Sai|Сай|САЙ|Квонг|Cuong|Cường", re.I)
HOME = {"en": "/", "vi": "/vi/"}
e = html.escape

# Chữ trên giao diện. Nội dung cá nhân nằm trong content/profile.json.
UI = {
    "en": {
        "home": "Home", "pubs": "Publications", "blog": "AI &amp; Control", "ds": "AI &amp; Data Science",
        "research": "Research interests", "news": "News", "cv": "CV", "contact": "Contact", "follow": "Follow",
        "top_paper": "Most-cited paper", "chart": "Google Scholar citations per year",
        "chart_note": "Updated {d}", "citations": "citations",
        "all": "All", "journal": "Journals", "conference": "Conferences", "chapter": "Book chapters",
        "vi": "Vietnamese", "ru": "Russian", "other": "Thesis, patents, other",
        "search": "Search title, author, venue", "newest": "Newest first", "most_cited": "Most cited",
        "count": "{n} of {m} items", "cited": "cited", "tag_vi": "in Vietnamese", "tag_ru": "in Russian",
        "pub_note": 'Citation counts from <a href="{u}">Google Scholar</a>, {d}. Where Scholar lists the same '
                    'paper more than once, its citations are added together here.',
        "blog_intro": "Notes on robotics, intelligent control, state estimation and learning for control "
                      "(mostly in Vietnamese).",
        "all_posts": "All posts →",
        "ds_more": "AI &amp; Data Science: earlier posts on data science with R and Python →",
        "no_posts": "The first posts are on their way.", "old_site": "Old site: Khoa Học Dữ Liệu",
        "min_read": "min read", "back": "AI &amp; Control",
        "gallery": "Gallery", "gallery_intro": "Photos from my professional activities.",
        "all_photos": "View all photos →",
    },
    "vi": {
        "home": "Trang chủ", "pubs": "Công bố", "blog": "AI &amp; Điều khiển", "ds": "AI &amp; Data Science",
        "research": "Hướng nghiên cứu", "news": "Tin tức", "cv": "Lý lịch", "contact": "Liên hệ", "follow": "Theo dõi",
        "top_paper": "Bài trích dẫn nhiều nhất", "chart": "Số trích dẫn Google Scholar theo năm",
        "chart_note": "Cập nhật {d}", "citations": "trích dẫn",
        "all": "Tất cả", "journal": "Tạp chí", "conference": "Hội nghị", "chapter": "Chương sách",
        "vi": "Tiếng Việt", "ru": "Tiếng Nga", "other": "Luận án, sáng chế, khác",
        "search": "Tìm theo tên bài, tác giả, nơi đăng", "newest": "Mới nhất", "most_cited": "Trích dẫn nhiều nhất",
        "count": "{n} / {m} mục", "cited": "trích dẫn", "tag_vi": "tiếng Việt", "tag_ru": "tiếng Nga",
        "pub_note": 'Số trích dẫn lấy từ <a href="{u}">Google Scholar</a>, {d}. Bài xuất hiện nhiều lần trên '
                    'Scholar được gộp lại và cộng dồn trích dẫn.',
        "blog_intro": "Ghi chép về robot, điều khiển thông minh, ước lượng trạng thái và học máy cho điều khiển.",
        "all_posts": "Tất cả bài viết →",
        "ds_more": "AI &amp; Data Science: các bài cũ về khoa học dữ liệu với R và Python →",
        "no_posts": "Các bài viết đầu tiên đang được chuẩn bị.", "old_site": "Trang cũ: Khoa Học Dữ Liệu",
        "min_read": "phút đọc", "back": "AI &amp; Điều khiển",
        "gallery": "Hình ảnh", "gallery_intro": "Một số hình ảnh hoạt động chuyên môn.",
        "all_photos": "Xem tất cả ảnh →",
    },
}


def t(x, lang):
    """A profile value is either one string for both languages or {"en": ..., "vi": ...}."""
    if isinstance(x, dict):
        return x.get(lang) or x.get("en") or x.get("vi") or ""
    return x


# ---------------------------------------------------------------- page shell
def layout(profile, lang, title, description, active, main, extra_head="", switch=None):
    L, h = UI[lang], HOME[lang]
    nav = [(L["home"], h, "home"), (L["pubs"], h + "#publications", "pubs"),
           (L["blog"], "/ai-control/", "blog"), (L["ds"], "/ai-data-science/", "ds"),
           (L["research"], h + "#research", "research"), (L["news"], h + "#news", "news"),
           (L["gallery"], h + "gallery/", "gallery"),
           (L["cv"], h + "#cv", "cv"), (L["contact"], h + "#contact", "contact")]
    if not profile.get("news"):  # no news -> no menu entry
        nav = [n for n in nav if n[2] != "news"]
    nav_html = "\n".join(
        f'<li><a href="{u}"{" aria-current=page" if k == active else ""}>{label}</a></li>' for label, u, k in nav)
    switch = switch or HOME
    langs = " · ".join(
        f"<b>{code.upper()}</b>" if code == lang else f'<a href="{switch[code]}" hreflang="{code}">{code.upper()}</a>'
        for code in ("en", "vi"))
    follow = " ".join(f'<a href="{e(l["url"])}">{e(l["label"])}</a>' for l in profile["links"])
    name = e(t(profile["name"], lang))
    year = dt.date.today().year
    return f"""<!doctype html>
<html lang="{lang}">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title}</title>
<meta name="description" content="{e(description)}">
<link rel="icon" type="image/png" sizes="32x32" href="/images/favicon-32.png?v=2">
<link rel="icon" type="image/png" sizes="192x192" href="/images/favicon-192.png?v=2">
<link rel="apple-touch-icon" href="/images/favicon-180.png?v=2">
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=Spectral:ital,wght@0,400;0,500;0,600;1,400&family=Inter:wght@400;500;600&display=swap" rel="stylesheet">
<link rel="stylesheet" href="/assets/site.css">
{extra_head}
</head>
<body>
<div class="page">
<aside class="side">
  <a class="me" href="{h}"><img src="{e(profile["photo"])}" alt="" width="72" height="72"><span>{name}</span></a>
  <div class="lang" aria-label="Language">{langs}</div>
  <nav aria-label="Main navigation"><ul>
{nav_html}
  </ul></nav>
  <div class="follow"><span>{L["follow"]}</span>{follow}</div>
</aside>
<main class="main">
{main}
<footer class="foot"><img src="/images/favicon-32.png?v=2" alt="" width="20" height="20">© {year} {name} · <a href="/ai-data-science/">{L["old_site"]}</a></footer>
</main>
</div>
<script src="/assets/site.js" defer></script>
</body>
</html>
"""


# ---------------------------------------------------------------- homepage
def citation_card(pubs, L):
    cy = sorted(pubs["citations_per_year"].items())
    top = max(v for _, v in cy) or 1
    peak = max(cy, key=lambda kv: kv[1])[0]
    last = cy[-1][0]
    bars = "\n".join(
        f'<div class="bar{" peak" if y == peak else ""}{" part" if y == last else ""}">'
        f'<span class="v">{v}</span><i style="height:{v / top * 100:.1f}%"></i><span class="yr">{y}</span></div>'
        for y, v in cy)
    return f"""<div class="chart">
  <h3>{L["chart"]}</h3>
  <p>{L["chart_note"].format(d=e(pubs["updated"]), y=last)}</p>
  <div class="bars" role="img" aria-label="{L["chart"]}">{bars}</div>
  <div class="stats">
    <div><b>{pubs["citations"]}</b><span>{L["citations"]}</span></div>
    <div><b>{pubs["h_index"]}</b><span>h-index</span></div>
    <div><b>{pubs["i10_index"]}</b><span>i10-index</span></div>
  </div>
</div>"""


def authors_html(a):
    return ", ".join(f"<strong>{e(n)}</strong>" if ME.search(n) else e(n) for n in a.split(", "))


def publications_html(pubs, L):
    items = pubs["items"]
    chips = [f'<button class="chip" data-k="all" aria-pressed="true">{L["all"]} <span>{len(items)}</span></button>']
    for k in ("journal", "conference", "chapter", "vi", "ru", "other"):
        n = sum(k in (p["type"], p["lang"]) for p in items)
        if n:
            chips.append(f'<button class="chip" data-k="{k}" aria-pressed="false">{L[k]} <span>{n}</span></button>')
    rows = []
    for p in sorted(items, key=lambda p: (-p["year"], -p["cites"])):
        title = e(p["title"])
        if p.get("url"):
            title = f'<a href="{e(p["url"])}">{title}</a>'
        tag = f'<span class="tag">{L["tag_" + p["lang"]]}</span>' if p["lang"] in ("vi", "ru") else ""
        cites = f'<b>{p["cites"]}</b>{L["cited"]}' if p["cites"] else ""
        text = e(f'{p["title"]} {p["authors"]} {p["venue"]}'.lower())
        rows.append(
            f'<li class="pub" data-y="{p["year"]}" data-c="{p["cites"]}" data-k="{p["type"]} {p["lang"]}" data-s="{text}">\n'
            f'  <div class="y">{p["year"]}</div>\n'
            f'  <div><div class="t">{title}</div><div class="a">{authors_html(p["authors"])}</div>'
            f'<div class="v">{e(p["venue"])}{tag}</div></div>\n'
            f'  <div class="c">{cites}</div>\n</li>')
    n = len(items)
    return f"""<div class="tools" id="pubfilters">{"".join(chips)}</div>
<div class="tools">
  <input id="q" type="search" placeholder="{L["search"]}" aria-label="{L["search"]}">
  <select id="sort" aria-label="{L["pubs"]}"><option value="year">{L["newest"]}</option><option value="cites">{L["most_cited"]}</option></select>
</div>
<div class="count" id="count" data-tpl="{L["count"]}">{L["count"].format(n=n, m=n)}</div>
<ol class="pubs" id="pubs">
{chr(10).join(rows)}
</ol>
<p class="note">{L["pub_note"].format(u=e(pubs["scholar_url"]), d=e(pubs["updated"]))}</p>"""


def post_cards(posts, L, limit=None):
    if not posts:
        return f'<p class="muted">{L["no_posts"]}</p>'
    return '<div class="posts">' + "\n".join(
        f'<a class="post" href="{p["url"]}" lang="{p["lang"]}"><time>{fmt_date(p["date"])}</time>'
        f'<h3>{e(p["title"])}</h3><p>{e(p.get("summary", ""))}</p></a>' for p in posts[:limit]) + "</div>"


def cv_item(text):
    """'Đại học: ...' -> label before the first colon is shown in bold."""
    label, sep, rest = text.partition(": ")
    if sep and len(label) <= 25:
        return f"<strong>{e(label)}:</strong> {e(rest)}"
    return e(text)


def build_home(profile, pubs, posts, lang):
    L = UI[lang]
    top = max(pubs["items"], key=lambda p: p["cites"])
    top_url = top.get("url") or "#publications"
    bio_list = [t(b, lang) for b in profile["bio"]]
    bio = "\n".join(f'<p class="role">{b}</p>' for b in bio_list)
    news = "\n".join(f'<li><span class="d">{e(n["date"])}</span><span>{t(n["text"], lang)}</span></li>'
                     for n in profile.get("news", []))
    if news:  # section is shown only when there is news
        news = f'<section id="news"><h2>{L["news"]}</h2><ul class="news">{news}</ul></section>'
    research = "\n".join(f'<div class="area"><h3>{e(t(r["title"], lang))}</h3><p>{e(t(r["text"], lang))}</p></div>'
                         for r in profile["research"])
    cv = "\n".join(f'<div><h3>{e(t(c["heading"], lang))}</h3><ul>'
                   + "".join(f"<li>{cv_item(t(i, lang))}</li>" for i in c["items"]) + "</ul></div>" for c in profile["cv"])
    email = e(profile["email"])
    main = f"""<section class="hero" id="bio">
  <div>
    <h1>{e(t(profile["name"], lang))}</h1>
    <div class="alt">{e(t(profile["name_alt"], lang))}</div>
    {bio}
    <div class="links">
      <a class="btn solid" href="{e(profile["links"][0]["url"])}">Google Scholar</a>
      <a class="btn" href="{e(top_url)}">{L["top_paper"]}</a>
      <a class="btn" href="mailto:{email}">Email</a>
    </div>
    <div class="mail">{email}</div>
  </div>
  {citation_card(pubs, L)}
</section>

{news}

<section id="research"><h2>{L["research"]}</h2><div class="areas">{research}</div></section>

<section id="publications"><h2>{L["pubs"]}</h2>
{publications_html(pubs, L)}
</section>

<section id="writing"><h2>{L["blog"]}</h2>
<p class="muted">{L["blog_intro"]}</p>
{post_cards(posts, L, 4)}
<p class="more"><a href="/ai-control/">{L["all_posts"]}</a> &nbsp;·&nbsp; <a href="/ai-data-science/">{L["ds_more"]}</a></p>
</section>

<section id="cv"><h2>{L["cv"]}</h2><div class="cols">{cv}</div></section>

{gallery_strip(profile, lang)}

<section id="contact"><h2>{L["contact"]}</h2>
<p>Email: <a href="mailto:{email}">{email}</a></p>
</section>"""
    alt = '<link rel="alternate" hreflang="en" href="/">\n<link rel="alternate" hreflang="vi" href="/vi/">'
    desc = re.sub("<[^>]+>", "", " ".join(bio_list))[:300]
    out = ROOT / HOME[lang].strip("/") / "index.html"
    write(out, layout(profile, lang, e(t(profile["name"], lang)), desc, "home", main, alt))


# ---------------------------------------------------------------- blog
MATH_RE = re.compile(r"(\$\$.+?\$\$|\\\[.+?\\\]|\\\(.+?\\\)|(?<![\\$])\$(?!\s)[^$\n]+?(?<!\s)\$)", re.S)
FENCE_RE = re.compile(r"(^```.*?^```|^~~~.*?^~~~)", re.S | re.M)
POST_HEAD = """<script>window.MathJax={tex:{inlineMath:[['$','$'],['\\\\(','\\\\)']],displayMath:[['$$','$$'],['\\\\[','\\\\]']]}};</script>
<script src="https://cdn.jsdelivr.net/npm/mathjax@3.2.2/es5/tex-chtml.js" async></script>
<link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/highlight.js/11.9.0/styles/github.min.css">
<script src="https://cdnjs.cloudflare.com/ajax/libs/highlight.js/11.9.0/highlight.min.js" defer></script>"""


def fmt_date(d):
    return f"{d.day:02d}/{d.month:02d}/{d.year}"


def render_md(text):
    """Markdown -> HTML; LaTeX is kept as-is for MathJax (fenced code untouched)."""
    stash = []

    def keep(m):
        stash.append(m.group(0))
        return f"\x00M{len(stash) - 1}\x00"

    parts = FENCE_RE.split(text)
    for i in range(0, len(parts), 2):
        parts[i] = MATH_RE.sub(keep, parts[i])
    out = markdown.markdown("".join(parts),
                            extensions=["fenced_code", "tables", "footnotes", "attr_list", "toc", "sane_lists"],
                            extension_configs={"toc": {"slugify": _slugify_unicode}},
                            output_format="html5")
    out = re.sub(r"\x00M(\d+)\x00", lambda m: e(stash[int(m.group(1))], quote=False), out)
    return re.sub(r'(src|href)="images/', r'\1="/ai-control/images/', out)


def load_posts():
    posts = []
    for path in sorted((CONTENT / "posts").glob("*.md")):
        if path.name.startswith("_"):
            continue
        m = re.match(r"(\d{4}-\d{2}-\d{2})-(.+)", path.stem)
        if not m:
            print(f"  bỏ qua {path.name}: tên file phải dạng YYYY-MM-DD-ten-bai.md")
            continue
        text = path.read_text(encoding="utf-8").replace("\r\n", "\n")
        meta = {}
        if text.startswith("---\n"):
            head, _, text = text[4:].partition("\n---\n")
            for line in head.splitlines():
                if ":" in line:
                    k, v = line.split(":", 1)
                    meta[k.strip().lower()] = v.strip().strip("\"'")
        if meta.get("draft", "").lower() == "true":
            print(f"  bỏ qua (draft): {path.name}")
            continue
        meta.update(date=dt.datetime.strptime(m.group(1), "%Y-%m-%d").date(), slug=m.group(2), url=f"/ai-control/{m.group(2)}/",
                    lang="en" if meta.get("lang", "vi").lower().startswith("en") else "vi",
                    tags=[x.strip() for x in meta.get("tags", "").split(",") if x.strip()],
                    body=render_md(text))
        meta.setdefault("title", m.group(2).replace("-", " "))
        posts.append(meta)
    return sorted(posts, key=lambda p: p["date"], reverse=True)


def build_blog(profile, posts):
    for p in posts:
        L = UI[p["lang"]]
        words = len(re.sub(r"<[^>]+>", " ", p["body"]).split())
        tags = "".join(f'<span class="tag">{e(x)}</span>' for x in p["tags"])
        main = f"""<article class="article">
<a class="back" href="/ai-control/">← {L["back"]}</a>
<h1>{e(p["title"])}</h1>
<div class="meta">{e(t(profile["name"], p["lang"]))} · {fmt_date(p["date"])} · {max(1, round(words / 200))} {L["min_read"]} {tags}</div>
{p["body"]}
</article>"""
        write(OUT_BLOG / p["slug"] / "index.html",
              layout(profile, p["lang"], f'{e(p["title"])} | {e(t(profile["name"], p["lang"]))}',
                     p.get("summary", p["title"]), "blog", main, POST_HEAD))
    # The list page is Vietnamese (most posts are); English posts are marked EN.
    L = UI["vi"]
    rows = "\n".join(
        f'<li><time>{fmt_date(p["date"])}</time><div lang="{p["lang"]}"><a href="{p["url"]}">{e(p["title"])}</a>'
        f'{" <span class=tag>EN</span>" if p["lang"] == "en" else ""}<p>{e(p.get("summary", ""))}</p></div></li>'
        for p in posts) or f'<li>{L["no_posts"]}</li>'
    main = f"""<section class="first"><h1>{L["blog"]}</h1>
<p class="muted">{L["blog_intro"]}</p>
<p class="muted" lang="en">{UI["en"]["blog_intro"]}</p>
<ul class="postlist">{rows}</ul>
<p class="more"><a href="/ai-data-science/">{L["ds_more"]}</a></p>
</section>"""
    write(OUT_BLOG / "index.html",
          layout(profile, "vi", f'{L["blog"]} | {e(t(profile["name"], "vi"))}', L["blog_intro"], "blog", main))
    images = CONTENT / "images"
    if images.is_dir():
        shutil.copytree(images, OUT_BLOG / "images", dirs_exist_ok=True)
    # remove pages of posts whose .md file was deleted (or turned into a draft)
    keep = {p["slug"] for p in posts} | {"images"}
    for d in OUT_BLOG.iterdir():
        if d.is_dir() and d.name not in keep and (d / "index.html").exists():
            shutil.rmtree(d)
            print(f"  đã xóa trang cũ: ai-control/{d.name}/")


# ---------------------------------------------------------------- gallery
PHOTO_RE = re.compile(r"\.(jpe?g|png|webp)$", re.I)
GALLERY_OUT = ROOT / "assets" / "gallery"          # generated: web-size photos + thumbs/, safe to wipe
_gallery_cache = None


def _resize(src, dest, size, quality):
    from PIL import Image, ImageOps
    if dest.exists() and dest.stat().st_mtime >= src.stat().st_mtime:
        with Image.open(src) as s, Image.open(dest) as d:   # headers only: cheap
            if max(d.size) == min(size, max(s.size)):
                return                                       # up to date
    dest.parent.mkdir(parents=True, exist_ok=True)
    with Image.open(src) as im:
        im = ImageOps.exif_transpose(im).convert("RGB")   # phone photos: apply EXIF rotation
        im.thumbnail((size, size))
        im.save(dest, quality=quality, optimize=True, progressive=True)


def gallery_albums(profile):
    """[{key, title, photos: [(web url, thumb url, caption)]}], first album = shown by default.

    Each album is a folder of original photos; the site shows resized copies from assets/gallery/<key>/.
    """
    global _gallery_cache
    if _gallery_cache is not None:
        return _gallery_cache
    g = profile.get("gallery") or {}
    albums, made = [], set()
    for a in g.get("albums", []):
        folder = ROOT / a["folder"]
        if not folder.is_dir():
            continue
        try:
            import PIL  # noqa: F401
        except ImportError:
            sys.exit("Gallery cần thư viện Pillow: chạy  pip install pillow")
        photos = []
        for f in sorted(folder.iterdir(), key=lambda p: p.name.lower()):
            if not f.is_file() or not PHOTO_RE.search(f.name) or f.name in g.get("exclude", []):
                continue
            slug = re.sub(r"[^a-z0-9]+", "-", f.stem.lower()).strip("-") + ".jpg"
            web = GALLERY_OUT / a["key"] / slug
            thumb = GALLERY_OUT / a["key"] / "thumbs" / slug
            _resize(f, web, 1920, 85)
            _resize(f, thumb, 720, 80)
            made.update({web, thumb})
            photos.append(("/" + web.relative_to(ROOT).as_posix(), "/" + thumb.relative_to(ROOT).as_posix(),
                           g.get("captions", {}).get(f.name, "")))
        if photos:
            albums.append({"key": a["key"], "title": a.get("title", a["key"]), "photos": photos})
    if albums:  # remove generated files of photos that were moved or deleted
        for old in GALLERY_OUT.rglob("*.jpg"):
            if old not in made:
                old.unlink()
        for d in sorted(GALLERY_OUT.rglob("*"), reverse=True):   # then drop empty folders
            if d.is_dir() and not any(d.iterdir()):
                d.rmdir()
    _gallery_cache = albums
    return albums


def gallery_count(profile):
    return sum(len(a["photos"]) for a in gallery_albums(profile))


def photo_grid(photos, lang, limit=None, attrs=""):
    items = []
    for url, thumb, cap in photos[:limit]:
        c = e(t(cap, lang)) if cap else ""
        items.append(f'<a class="ph" href="{url}" data-lightbox data-caption="{c}">'
                     f'<img src="{thumb}" alt="{c}" loading="lazy"></a>')
    return f'<div class="gallery"{attrs}>' + "".join(items) + "</div>"


def gallery_strip(profile, lang):
    """Homepage preview: the default (first) album only."""
    albums = gallery_albums(profile)
    if not albums:
        return ""
    L = UI[lang]
    return (f'<section id="gallery"><h2>{L["gallery"]}</h2>{photo_grid(albums[0]["photos"], lang, 6)}'
            f'<p class="more"><a href="{HOME[lang]}gallery/">{L["all_photos"]}</a></p></section>')


def build_gallery(profile, lang):
    albums = gallery_albums(profile)
    if not albums:
        return
    L = UI[lang]
    tabs = "".join(
        f'<button class="chip" role="tab" data-album="{a["key"]}" aria-selected="{str(i == 0).lower()}">'
        f'{e(t(a["title"], lang))} <span>{len(a["photos"])}</span></button>' for i, a in enumerate(albums))
    grids = "\n".join(
        photo_grid(a["photos"], lang, attrs=f' data-album="{a["key"]}" role="tabpanel"' + ("" if i == 0 else " hidden"))
        for i, a in enumerate(albums))
    main = f"""<section class="first"><h1>{L["gallery"]}</h1>
<p class="muted">{L["gallery_intro"]}</p>
<div class="tools" role="tablist" id="albums">{tabs}</div>
{grids}
</section>"""
    out = ROOT / HOME[lang].strip("/") / "gallery" / "index.html"
    write(out, layout(profile, lang, f'{L["gallery"]} | {e(t(profile["name"], lang))}', L["gallery_intro"],
                      "gallery", main, switch={"en": "/gallery/", "vi": "/vi/gallery/"}))


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:  # write_text(newline=) needs 3.10+
        f.write(text)


def main():
    profile = json.loads((CONTENT / "profile.json").read_text(encoding="utf-8"))
    pubs = json.loads((CONTENT / "publications.json").read_text(encoding="utf-8"))
    posts = load_posts()
    build_blog(profile, posts)
    for lang in ("en", "vi"):
        build_home(profile, pubs, posts, lang)
        build_gallery(profile, lang)
    print(f"Xong: trang chủ EN (/) + VI (/vi/) + {len(posts)} bài trong ai-control/"
          f" + {gallery_count(profile)} ảnh trong gallery")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):  # Python 3.7+
        sys.stdout.reconfigure(encoding="utf-8")
    else:  # Python 3.6 (e.g. old Anaconda base)
        import io
        sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8")
    main()
