# Điều khiển CAN của mô hình bốn node

ECM dùng ADC ga khi người lái tự điều khiển. Encoder phản hồi RPM và tốc độ mô phỏng qua 021. Khi bật CC, ADAS chốt tốc độ đó và gửi mục tiêu qua 020. ECM điều khiển PWM theo mục tiêu và phản hồi encoder. Khi tắt CC/ACC hoặc nhường ga, lệnh 020 đưa ECM về ADC ga.

Giao thức này gộp thông tin ga thô và phanh chân vào 021, bỏ 022 và 023. Lệnh điều khiển nằm trong 020. Trạng thái 051 phục vụ màn hình.

## Các gói tin

CAN chuẩn 11 bit, 125 kbit/s. Byte đánh số từ 0.

| ID | Phát → nhận | DLC | Nội dung | Chu kỳ |
|---|---|---:|---|---|
| 010 | ADAS → ECM, BCM, Cluster | 1 | Phanh tự động 0/1 | 50 ms và khi đổi |
| 011 | ECM → BCM, Cluster | 1 | Phanh tổng hợp đã áp dụng 0/1 | 50 ms và khi đổi |
| 020 | ADAS → ECM | 3 | RPM mục tiêu/10, km/h mục tiêu, điều khiển | 50 ms và khi đổi điều khiển |
| 021 | ECM → ADAS, BCM, Cluster | 4 | RPM đo/10, km/h mô phỏng, ga thô 0–100%, phanh chân 0/1 | 50 ms và khi đổi phanh chân |
| 030 | ADAS → BCM, Cluster | 6 | Mức/cm trái, mức/cm trước, mức/cm phải | 100 ms |
| 040 | ECM → Cluster | 1 | Góc lái có dấu −45…45°, 80 hex khi lỗi | 100 ms |
| 050 | BCM → ADAS, ECM, Cluster | 1 | Bit 0 ACC, bit 1 CC, bit 2 AEB | 100 ms và khi đổi |
| 051 | ADAS → Cluster | 8 | Version=2, CC, ACC, AEB, flags, tốc độ chốt, mục tiêu, lý do | 100 ms |
| 060 | BCM → Cluster | 1 | Bit 0 trái, bit 1 hazard, bit 2 phải | 100 ms và khi đổi |
| 070 | ECM → Cluster | 2 | Nhiên liệu %, nhiệt độ nước °C | 500 ms |

Trong 021, ga FF hex báo ADC thiếu mẫu. Encoder thiếu mẫu dùng cặp FF FF ở hai byte đầu. Byte phanh chân vẫn có hiệu lực để BCM hủy CC/ACC. ADAS yêu cầu DLC 4 để tự điều khiển. Cluster có thể đọc DLC 2 cũ để hiển thị. ADAS hiện ECM FORMAT khi gặp frame cũ. ADAS lấy km/h trực tiếp từ byte 1.

ECM quy đổi km/h = round(min(240, abs(RPM) × 240 / 270)). 208 RPM cho 15 B9 hex, hiển thị 210 RPM và 185 km/h sau lượng tử hóa. 270 RPM cho 1B F0 hex. ADC mức chất lỏng đầy hiện tạm hiệu chuẩn ở 2048, cần chỉnh ECM_FUEL_FULL_ADC theo giá trị thực trên mạch.

## Chuyển nguồn điều khiển

| Byte 2 của 020, hex | ECM thực hiện |
|---|---|
| 00 | Dùng ADC ga |
| 01 | Dùng mục tiêu ACC ở byte 1 |
| 02 | Dùng mục tiêu CC ở byte 1 |
| 80 | Ngắt lực kéo, ví dụ AEB hoặc lỗi bộ điều khiển |
| 81 | Ngắt lực kéo khi ACC giữ dừng hoặc lỗi |
| 82 | Ngắt lực kéo khi CC lỗi |

Lệnh về ADC ga và lệnh ngắt lực kéo có hai byte đầu bằng 00 00. Mục tiêu 0 với điều khiển 01/02 cũng đưa PWM về 0. 010 và phanh chân được xét trước điều khiển tốc độ. Lệnh phanh đã xác nhận chỉ nhả bằng thông điệp nhả hợp lệ.

050 thể hiện lựa chọn từ nút. ECM nhận OFF để hủy ngay, kiểm tra đúng CC/ACC khi nhận 020 và dừng tự điều khiển nếu quá 500 ms mất lệnh hoặc lựa chọn. Chưa có lệnh tự điều khiển thì ADC ga vẫn hoạt động. Nếu đang tự điều khiển mà mất lệnh, ECM giữ ngắt lực kéo cho đến khi có OFF hoặc 020 trả quyền về người lái. 051 có thể chậm, mất hoặc đến sau 020 mà không làm thay đổi PWM.

CC và ACC chốt tốc độ hiện tại trong dải 5–240 km/h mô phỏng. Nếu bật khi đứng yên, chế độ chờ đến khi đủ tốc độ và dữ liệu. CC dùng PI giữ tốc độ. ECM khởi tạo PI từ duty đang áp dụng để giảm bước nhảy khi chuyển sang CC. ACC chốt cùng cách rồi giới hạn mục tiêu theo khoảng cách trước, có bám, dừng và giữ dừng. Tại 185 km/h, khoảng trống để ACC đạt đủ tốc độ chốt khoảng 108 cm theo hệ số mô hình hiện tại. Đặt vật trước ở 150 cm khi thử chốt, sau đó đưa gần để quan sát bám.

Người lái tăng ga vượt ngưỡng thì ADAS tạm trả quyền điều khiển qua 020. Khi ga trở lại ngưỡng, chế độ tiếp tục theo máy trạng thái. Phanh chân hủy CC/ACC. Mất dữ liệu sau khi đã kích hoạt yêu cầu OFF rồi chọn lại sau khi dữ liệu hồi phục. CC vẫn giữ tốc độ khi cảm biến trước thiếu mẫu, đồng thời 051 báo lỗi riêng của AEB. ACC cần cảm biến trước hợp lệ.

~~~mermaid
flowchart LR
    ADC[ADC ga] --> ECM[ECM chọn nguồn]
    ENC[Encoder] --> FB[021 phản hồi 4 byte]
    FB --> ADAS[CC / ACC]
    BTN[Nút BCM 050] --> ADAS
    SON[Cảm biến trước] --> ADAS
    ADAS --> CMD[020 mục tiêu và điều khiển]
    CMD --> ECM
    ECM --> PWM[PWM động cơ]
    ADAS --> BRAKE[010 phanh ưu tiên]
    BRAKE --> ECM
    ADAS --> STATUS[051 hiển thị]
~~~

## Phanh khẩn cấp

Cảnh báo AEB bắt đầu khi đang chuyển động và khoảng cách trước tối đa 50 cm, tương ứng mức 2 trở vào. Phanh bắt đầu ở tối đa 20 cm với hai mẫu gần xác nhận. Tối đa 8 cm có thể phanh ngay. TTC không gây phanh từ ngoài vùng 20 cm. Hysteresis nhả dùng 35 cm, ba mẫu rõ, thời gian giữ tối thiểu 300 ms và điều kiện tốc độ/ga để tránh nhấp nhả. Đây là hiệu chuẩn cho mô hình trên bàn.

BCM điều khiển còi theo cảm biến trái/phải với ba chu kỳ 1.400/800/250 ms. Cảm biến trước phục vụ AEB/ACC.

## Nạp và kiểm tra

Nạp ECM, BCM, ADAS cùng giao thức này rồi build/deploy Cluster. Các chân CubeMX và năm task mỗi firmware dùng cấu hình hiện có. Bật Keep User Code when re-generating. Thay đổi firmware nằm trong vùng USER CODE.

1. Bật hệ thống với CC/ACC tắt. Xem 021 có DLC 4 và 020 có DLC 3. 021 vẫn phát khi ga bằng 0. Động cơ chạy theo biến trở.
2. Cho động cơ quay khoảng 180 km/h, đặt vật trước 150 cm, nhấn CC. 050 chuyển sang 06 nếu AEB bật. 020 chuyển sang điều khiển 02 và giữ mục tiêu gần tốc độ lúc chọn. Nhả ga để xác nhận vòng giữ tốc độ.
3. Tắt CC rồi chọn ACC. 050 chuyển sang 05, 020 điều khiển 01. Dịch vật trước gần dần để xem mục tiêu giảm. Kiểm tra phanh chân hủy chế độ.
4. Thử vật trước 60, 40, 25, 15 cm để kiểm tra vùng cảnh báo/phanh. Khoảng cách trước ở cặp giữa của 030.
5. Rút dây CAN ADAS khi đang giữ tốc độ để xác nhận PWM về 0 khi hết hạn. Nối lại, OFF rồi chọn lại để tiếp tục.

Ghi trace trên Pi bằng lệnh sau.

~~~sh
candump -tz can0,010:7FF,011:7FF,020:7FF,021:7FF,030:7FF,050:7FF,051:7FF
~~~

CC giữ 185 km/h dùng 020#15B902. 020#000000 trả về ga, 020#000080 ngắt lực kéo. 021#15B92000 báo 210 RPM, 185 km/h, ga 32%, nhả phanh.

Việc rà soát chưa tái hiện được treo phần cứng. Các task có giới hạn lượng xử lý, TX mục tiêu 50 ms và trạng thái 100 ms, không có vòng chờ CAN trong vùng khóa ngắt. Cần ghi trace kèm bộ đếm task khi thử trên board nếu còn treo.

Ba firmware đã liên kết Cortex-M3 trong giới hạn 64 KiB Flash và 20 KiB RAM. Kiểm thử thực thi hàm nguồn gồm hơn 50.000 trường hợp liên thông, 40.757 trường hợp ADAS, bài thử chuyển quyền ECM và 491 tình huống BCM. Bộ giải mã C++ Cluster đã kiểm tra frame 021 mới, version 051 và dữ liệu lỗi. Chưa thử thời gian thực trên board.
