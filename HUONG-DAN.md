# Hướng dẫn nhanh

## Mẫu bố cục
- Bố cục: https://rpg.ifi.uzh.ch/people_scaramuzza.html

## Viết bài
Tạo file `content/posts/YYYY-MM-DD-ten-bai.md`:

```markdown
---
title: Tên bài
summary: Một-hai câu tóm tắt.
tags: MPC, Robot
---

Nội dung Markdown. Công thức $u = K_p e$ hoặc $$ \dot x = Ax + Bu $$
![Mô tả](images/ten-anh.png)
```

- Ảnh trong bài: `content/images/`
- Chưa đăng: thêm `draft: true` · Bài tiếng Anh: thêm `lang: en` · Xóa bài: xóa file `.md`
- Tiểu sử, lý lịch: `content/profile.json` · Bài báo: `content/publications.json`
- Ảnh gallery: `about-me/gallery/gallery/hoat-dong/` hoặc `.../ca-nhan/`
- Cập nhật trích dẫn: nháy đúp `cap-nhat-trich-dan.bat`

## Mỗi lần cập nhật

```
python tools/build.py
git add -A
git commit -m "Mô tả ngắn"
git push origin master
```

Xem thử trước: `python -m http.server 8000` → http://localhost:8000
