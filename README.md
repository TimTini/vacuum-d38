# Bộ nối máy hút D38

Mẫu in 3D gồm đầu nối máy, đầu hút khe, ống bọc TPU và mẫu ngắn để thử độ vừa. Dự án cũng có giá đỡ điều chỉnh được cho máy Deerma DX115C.

- [Add-in đầu nối và đầu hút khe](fusion/VacuumD38/)
- [Add-in ống bọc mềm và mẫu thử](fusion/VacuumTPU/)
- [Add-in nôi DX115C](fusion/DX115CStand/)
- [STL](exports/) và [STL nôi DX115C](exports/dx115c-stand-v3/)

Nạp add-in tương ứng qua **Utilities → Scripts and Add-Ins** trong Fusion. Cổ đực trơn danh nghĩa Ø38 × 30 mm. Ống bọc được dựng theo ống Ø35 mm trong và Ø38 mm ngoài, dùng TPU 95A. Thử mẫu ống bọc ngắn trước khi in phần đầy đủ. Lắp thực tế và độ kín trên ống, máy chưa được xác nhận.

Hình học bộ nối và nôi được dựng riêng. Tên thiết bị dùng để chỉ kích thước và kiểu thiết bị mà mẫu hướng tới.

## Giá đỡ DX115C bốn nấc

![Giá đỡ DX115C bốn nấc với viền bo và các ô thoáng](docs/images/DX115C-four-position.png)

[Tải bản Fusion F3D](exports/dx115c-two-saddle/DX115C-two-saddle-preview.f3d) để xem hoặc chỉnh trong **Modify → Change Parameters**. Để dựng lại từ mã nguồn, nạp thư mục [DX115CStand](fusion/DX115CStand/) bằng **Utilities → Scripts and Add-Ins**, rồi chọn **Preview DX115C Two Saddles**. Lệnh **Build DX115C Stand** dựng phiên bản V3 nghiêng 45° và xuất STL.

Hai mặt tì đáy phẳng cao **100 mm** phía đầu máy và **200 mm** phía tay cầm. Bốn nấc mỗi bên cách tâm đế **55, 75, 95 và 115 mm**. Đế ghép bằng mộng đuôi cá trượt đứng và có viền danh nghĩa **20 mm**. Mẫu mới được cung cấp ở định dạng F3D.

Đã mở lại F3D trong Fusion và kiểm 16 tổ hợp đặt gối. Cả 21 sketch đều khóa đủ. Tiết diện nhỏ nhất đo được là 5,8 mm ở mép gối. Độ vừa, tải và độ rung khi vận hành vẫn cần thử trên máy thật.
