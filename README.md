# svcuong.github.io

Trang cá nhân của Sái Văn Cường.

## Cấu trúc

| Đường dẫn | Nội dung | Sửa? |
|---|---|---|
| `content/profile.json` | Tiểu sử, tin tức, hướng nghiên cứu, CV, liên hệ. Mỗi đoạn chữ ghi `{"en": "...", "vi": "..."}` | ✏️ |
| `content/publications.json` | Bài báo, số trích dẫn, h-index (theo Google Scholar) | ✏️ |
| `content/posts/` | Bài viết mục **AI & Điều khiển**, mỗi bài 1 file `.md` | ✏️ |
| `content/images/` | Ảnh dùng trong bài viết | ✏️ |
| `tools/build.py` | Công cụ tạo trang | |
| `index.html` (EN), `vi/` (VI), `ai-control/` | **Tự sinh** từ `content/`, không sửa tay | |
| `ai-data-science/` và `post/`, `blog/`, `tutorials/`, `project/`, … | Trang cũ (Khoa Học Dữ Liệu), giữ nguyên | |

## Viết bài mới

1. Tạo file `content/posts/2026-12-15-ten-bai.md` (ngày + tên không dấu, nối bằng `-`):

   ```markdown
   ---
   title: Điều khiển PID cho robot bám đường
   summary: Một-hai câu tóm tắt hiện ở trang danh sách.
   tags: PID, Robot
   ---

   Nội dung viết bằng Markdown. Công thức: $u = K_p e$ hoặc
   $$ \dot x = Ax + Bu $$

   ![Sơ đồ](images/pid.png)
   ```

   Thêm dòng `draft: true` vào phần đầu nếu bài chưa muốn đăng.
   Bài viết bằng tiếng Anh thì thêm dòng `lang: en` (mặc định là tiếng Việt).

2. Ảnh để trong `content/images/`.
3. Chạy:

   ```
   pip install markdown        # chỉ lần đầu
   python tools/build.py
   ```

4. Commit và push lên GitHub.

## Cập nhật số trích dẫn

Nháy đúp **`cap-nhat-trich-dan.bat`** (hoặc chạy `python tools/scholar.py`). Script tải
[Google Scholar](https://scholar.google.com/citations?user=qhiD3RUAAAAJ&hl=en), cập nhật tổng trích dẫn,
h-index, i10, biểu đồ theo năm và số cited từng bài trong `content/publications.json`, rồi build lại trang.
Sau đó commit + push.

- Mỗi bài có `scholar_ids`: các mã bài trên Scholar. Bài bị Scholar liệt kê trùng thì ghi nhiều mã, số cited được cộng dồn.
- Bài mới trên Scholar được tự thêm vào cuối file với `"type": "other"`: mở file sửa lại loại / tên / nơi đăng nếu cần.
- Nếu Scholar báo chặn (captcha), đợi vài giờ rồi chạy lại; file không bị thay đổi.
