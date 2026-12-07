# CC, ACC Stop & Go và AEB cho mô hình bốn node

Bản này thực hiện thiết kế ADAS sáu trang người dùng cung cấp ngày 04/12/2026 và mô tả ACC bổ sung. Các khoảng cách 10, 20, 50 cm và tốc độ 30, 50 km/h là hiệu chuẩn mô hình. Giữ tốc độ dùng phản hồi encoder và PI tại ECM, còn quyết định trạng thái nằm tại ADAS.

## ACC

| Trạng thái | Điều kiện | Mục tiêu và phanh |
|---|---|---|
| OFF | Chưa chọn ACC hoặc đã hủy | ECM dùng biến trở ga |
| ACTIVE / FREE | Khoảng cách trước >50 cm | Mục tiêu 50 km/h |
| ACTIVE / CRAWL | 20–50 cm, gồm cả hai đầu | Mục tiêu 30 km/h |
| STOP | Khoảng cách <20 cm | Mục tiêu 0, phanh bật, bắt đầu đếm 3 giây |
| HOLD | STOP đạt 3 giây | Giữ phanh, chờ người lái xác nhận |

Nếu khoảng cách trở lại ít nhất 20 cm trước 3 giây, STOP tự trở về ACTIVE. Tại đúng 3 giây, HOLD được ưu tiên kể cả khi nhận mẫu khoảng trống cùng lúc. Trong HOLD, đường thông thoáng tự nó không nhả phanh. Phải có mẫu ga mới tăng hơn 50 đơn vị ADC 12 bit và khoảng cách ít nhất 20 cm. Mốc so là mức ADC thấp nhất đã thấy sau khi vào HOLD. Nhấn ga khi vật vẫn chắn sẽ tiêu thụ lần xác nhận đó, nên cần nhả và nhấn lại sau khi đường rõ.

Ngưỡng 50 được hiểu là số đếm ADC trong thang 0–4095. ECM gửi số đếm sau lọc để tránh một xung nhiễu đơn lẻ. Thay ADAS_HOLD_PEDAL_DELTA_ADC nếu hiệu chuẩn bàn đạp thực tế cần khác.

ACC được phép khởi hành từ đứng yên sau thao tác chọn của người lái khi cảm biến và đường phía trước hợp lệ. ACTIVE dùng trực tiếp hai mục tiêu 30/50, còn ECM giới hạn tốc độ tăng PWM. Cảm biến trước thiếu dữ liệu thì ACC không phát lệnh tăng tốc. Khi đã chạy mà mất tín hiệu, cần OFF rồi chọn lại sau khi tín hiệu hồi phục.

~~~mermaid
stateDiagram-v2
    [*] --> OFF
    OFF --> ACTIVE: Chọn ACC và đủ dữ liệu
    ACTIVE --> STOP: d < 20 cm
    STOP --> ACTIVE: d >= 20 cm và t < 3 s
    STOP --> HOLD: t >= 3 s
    HOLD --> ACTIVE: d >= 20 cm và tăng ADC > 50
    ACTIVE --> OFF: Nút tắt hoặc phanh chân
    STOP --> OFF: Nút tắt hoặc phanh chân
    HOLD --> OFF: Nút tắt hoặc phanh chân
~~~

Timer của mô hình tính từ lúc phát lệnh STOP theo yêu cầu thiết kế. Mục STOP không đợi encoder xác nhận đứng yên mới bắt đầu đếm.

## CC

BCM chỉ chấp nhận nút CC khi mẫu 021 còn mới dưới 300 ms và tốc độ từ 30 km/h trở lên. Nếu dưới ngưỡng, 050 không bật bit CC. ADAS cũng kiểm tra ngưỡng lần nữa trước khi chốt. Tốc độ và PWM hiện tại được ghi nhận một lần khi chọn CC. Ga thấp hơn mức giữ tốc độ vẫn giữ CC. Khi yêu cầu duty từ bàn đạp vượt mốc chốt hơn 5 điểm phần trăm, CC hủy và trả quyền về ga. Mốc chốt lấy lớn hơn giữa duty đang áp dụng và duty bàn đạp tại lúc chọn để dung sai việc nhấn nút khi PWM còn đang tăng. Giới hạn 5 điểm thực hiện ý dung sai chân ga nhẹ trong ghi chú của bản vẽ.

CC đã hủy sẽ cần nhấn nút lại, không tự tiếp tục khi nhả ga. Phanh chân và AEB cũng hủy CC. Chọn CC khi dưới 30 km/h báo SPEED RANGE và cần tắt/chọn lại. CC giữ tốc độ độc lập với cảm biến trước, đồng thời AEB có thể báo thiếu cảm biến.

ECM khởi tạo PI theo PWM hiện tại khi chốt CC gần tốc độ đang chạy. Với mục tiêu ACC thấp hơn nhiều, ECM giảm PWM thay vì giữ duty cao của ga cũ. Ga điều khiển tay vẫn có bù khởi động 42%. PI khi động cơ đã quay được phép xuống dưới 42% để đạt mục tiêu 30/50 km/h. Khi khởi hành tự động từ dừng, ECM dùng một cửa sổ hỗ trợ khởi động tối đa 450 ms gồm tăng duty và giữ ngắn 42%, sau đó PI điều tiết toàn dải. Phanh, mục tiêu 0 hoặc mất quyền điều khiển hủy hỗ trợ này.

Các hệ số PI là hệ số bàn thử ban đầu. Cần đo RPM thực, PWM và thời gian đáp ứng để hiệu chỉnh trên JGB37-545 của người dùng.

## AEB và ba cảm biến

| Mức trong 030 | Khoảng cách | Hành vi |
|---|---|---|
| 0 | >50 cm | Không cảnh báo khoảng cách |
| 3 | >20 đến 50 cm | Cảnh báo xa, còi chậm |
| 2 | >10 đến 20 cm | Cảnh báo gần, còi trung bình |
| 1 | 2 đến 10 cm | Cảnh báo gần nhất, còi nhanh; cảm biến trước xác nhận vùng AEB khi đang chuyển động |
| FF | Thiếu mẫu hoặc ngoài khoảng đo hợp lệ | Cặp FF FF |

Mức 1 là gần nhất theo ghi chú trong PDF. BCM chọn mức nguy hiểm nhất giữa trái, trước và phải để điều khiển một còi. Còi bật 100 ms với chu kỳ 1.400/800/250 ms cho mức 3/2/1. Cặp giữa trong 030 thuộc cảm biến trước, vừa cảnh báo còi vừa phục vụ ACC/AEB. Mức 3 và 2 của cảm biến trước chỉ cảnh báo âm thanh, không tự kích hoạt AEB. Mức 1 vẫn kêu nhanh trong khi ADAS xét điều kiện phanh; BCM không tạo lệnh phanh từ dữ liệu khoảng cách.

AEB có ưu tiên trước CC/ACC và chỉ cảnh báo trong vùng mức 1, tối đa 10 cm. Phanh cần hai lần đo Echo mới liên tiếp ở tối đa 10 cm, đồng thời cả khoảng cách thô hiện tại và khoảng cách đã lọc đều ở trong vùng đó. Mỗi mẫu được tính một lần theo sequence của cảm biến; chạy lại task 10 ms không tính thêm mẫu. Mẫu xa hoặc không hợp lệ làm mất chuỗi xác nhận. Phạm vi trên 10 cm tiếp tục phục vụ ACC và cảnh báo điểm mù của BCM.

ACC quyết định FREE/CRAWL/STOP theo khoảng cách đã lọc, cùng số đo phát trong 030. Một mẫu thô giảm đột ngột còn 5 hoặc 15 cm trong khi số đo lọc vẫn là 30 cm sẽ không tự chuyển ACC sang phanh khẩn cấp hoặc STOP.

Cảm biến trước được quét danh định mỗi 130 ms. Xác nhận hai Echo thêm khoảng 130 ms sau mẫu gần đầu tiên; trường hợp vượt ngưỡng ngay sau lượt quét có thể cần khoảng 260 ms cộng trễ xử lý/CAN. Đây là lựa chọn lọc nhiễu của mô hình bàn thử, cần đo trên phần cứng.

Trong ACC STOP/HOLD khi xe đã đứng yên, vị trí biến trở ga đang giữ không được xem là xe đang chuyển động để kích hoạt AEB. Nếu tốc độ đo vẫn trên 2 km/h, AEB tiếp tục có quyền can thiệp trong vùng gần đã xác nhận. Ý định đạp ga khi điều khiển tay và khi chưa vào STOP/HOLD vẫn được xét.

Để nhả AEB cần ít nhất 20 cm, ba mẫu rõ, giữ tối thiểu 300 ms, xe đã dừng và ga đã nhả hoặc đang đạp phanh chân. Mất Echo hoặc đổi nút OFF không nhả một lệnh phanh đã khóa. Nếu mất đầu vào trong RECOVERY, bộ điều khiển quay lại BRAKING và chờ đủ điều kiện rõ đường trước khi phục hồi lại. Sau khi nhả, hệ thống về điều khiển tay; muốn giữ tốc độ phải chọn lại.

ACC tự STOP ở dưới 20 cm vẫn giữ lựa chọn ACC. BCM chỉ hủy theo phanh chân, AEB thực sự hoặc người lái hủy CC bằng ga.

## Giao thức CAN

CAN chuẩn 11 bit, 125 kbit/s. Giữ 020 và 021 đúng hai byte RPM/10 và km/h. Bỏ 022 và 023. Thông tin ADC ga, duty và phanh chân được gộp vào 070 trạng thái ECM. 051 phục vụ hiển thị và báo hủy lựa chọn về BCM, không tham gia cấp quyền cho ECM.

| ID | Phát → nhận | DLC | Nội dung |
|---|---|---:|---|
| 010 | ADAS → ECM, BCM, Cluster | 1 | Phanh tự động 0/1, gồm ACC STOP/HOLD và AEB |
| 011 | ECM → BCM, Cluster | 1 | Phanh tổng hợp đang áp dụng |
| 020 | ADAS → ECM | 2 | RPM mục tiêu/10, km/h mục tiêu; FF FF trả quyền về ga |
| 021 | ECM → ADAS, BCM, Cluster | 2 | RPM encoder/10, km/h mô phỏng |
| 030 | ADAS → BCM, Cluster | 6 | Mức/cm trái, mức/cm trước, mức/cm phải |
| 040 | ECM → Cluster | 1 | Góc lái có dấu −45…45°, 80 hex khi thiếu mẫu |
| 050 | BCM → ADAS, ECM, Cluster | 1 | Bit 0 ACC, bit 1 CC, bit 2 AEB |
| 051 | ADAS → BCM, Cluster | 8 | Version=4, CC, ACC, AEB, flags, tốc độ đặt, mục tiêu, lý do |
| 060 | BCM → Cluster | 1 | Bit 0 trái, bit 1 hazard, bit 2 phải |
| 070 | ECM → ADAS, BCM, Cluster | 8 | Nhiên liệu %, nhiệt độ °C, ADC ga thấp/cao, phanh chân, duty %, duty ga %, flags |

021 phát mỗi 50 ms. Hai byte đầu luôn là RPM encoder/10 và km/h do ECM quy đổi từ mốc 270 RPM → 240 km/h. Ví dụ 208 RPM thực cho 021#15B9, hiển thị 210 RPM và 185 km/h sau lượng tử hóa. Encoder thiếu mẫu dùng cặp FF FF.

070 phát mỗi 50 ms cho đầu vào điều khiển. Hai byte nhiên liệu/nhiệt độ được cache và cập nhật danh định 500 ms. ADC ga 12 bit ghép little endian ở byte 2–3, dùng FFFF khi lỗi. Byte 4 phanh chân là 0/1, byte 5 là duty đang áp dụng, byte 6 là duty ga yêu cầu. Flags byte 7 dùng bit 0 ADC hợp lệ, bit 1 encoder mới, bit 2 phanh chân hợp lệ. ADC lỗi không che mất phanh chân. Những trường này phục vụ đúng ngưỡng tăng ADC 50 count của HOLD và so duty khi hủy CC.

020 chỉ mang hai byte. FF FF trả quyền về ADC ga. 00 00 là mục tiêu dừng khi đang chọn CC/ACC. Các cặp hợp lệ khác là mục tiêu tự điều khiển, ECM lấy km/h ở byte 1. 050 quyết định đang chọn CC hay ACC và OFF hủy ngay. Chỉ chọn ON mà chưa có mục tiêu hợp lệ sẽ tiếp tục dùng ga. Lệnh tự điều khiển quá hạn 500 ms ngắt PWM; lệnh đến muộn không tự khởi động lại trước OFF hoặc thông điệp trả quyền hợp lệ.

Phanh 010 được ưu tiên độc lập với mục tiêu 020. AEB giữ 010 bật xuyên suốt BRAKING và RECOVERY, kể cả khi BCM đã hủy lựa chọn CC/ACC. Chỉ nhả sau khi đủ điều kiện phục hồi. 020 FF FF không nhả một lệnh phanh đang khóa.

010/020 phát mỗi 50 ms và khi đổi phanh/quyền điều khiển. 051/030 phát mỗi 100 ms. Thiếu đầu vào vẫn có các khung heartbeat lỗi, không ngừng toàn bộ TX. ADAS mới yêu cầu 021 DLC 2 và 070 DLC 8. ECM FORMAT cho biết firmware chưa đồng bộ.

Trong 051, các enum giữ số đã dùng để giảm thay đổi giao diện. CC 0 OFF, 1 STANDBY, 2 ACTIVE, 4 CANCELLED, 5 FAULT. ACC 0 OFF, 1 STANDBY, 2 FREE, 3 CRAWL, 6 STOP, 7 HOLD, 8 CANCELLED, 9 FAULT. AEB 0 OFF, 1 MONITOR, 2 WARNING, 3 BRAKING, 4 RECOVERY, 5 FAULT. Lý do 9 nay là DRIVER ACCEL, 10 SPEED RANGE, 13 ECM FORMAT và 14 STARTUP.

## Kiểm tra trên mô hình

Nạp đồng bộ ba firmware và build/deploy Cluster. Chân CubeMX và cấu hình task vẫn theo project hiện có. Thay đổi nằm trong USER CODE. Theo dõi các frame với lệnh sau.

~~~sh
candump -tz can0,010:7FF,011:7FF,020:7FF,021:7FF,030:7FF,050:7FF,051:7FF,070:7FF
~~~

1. CC/ACC OFF, thử ga và góc lái. 021 phải có DLC 2, 070 có DLC 8. ADC và hai duty nằm trong 070.
2. Tạo tốc độ trên 30 km/h, chọn CC, nhả ga. Mục tiêu 020 giữ giá trị lúc chọn. Tăng ga hơn ngưỡng duty chốt để xác nhận CC hủy; nhả ga không tự bật lại.
3. Chọn ACC với vật trước 60 cm, xác nhận mục tiêu 50 km/h. Đưa vật tới 30 cm để thấy mục tiêu 30 km/h. Đưa tới 15 cm để thấy STOP, mục tiêu 0 và đèn phanh.
4. Trả vật về 30 cm trước 3 giây để tự đi lại. Lặp lại và giữ 15 cm trên 3 giây để vào HOLD. Di chuyển vật ra nhưng giữ ga như cũ phải tiếp tục HOLD. Nhả rồi tăng ga hơn 50 ADC để xác nhận đi lại.
5. Khi động cơ quay, giữ vật trước ở 8 cm qua ít nhất hai lượt đo mới để thử AEB. Xác nhận CC/ACC tắt, phanh giữ và chỉ nhả khi đáp ứng điều kiện rõ đường/ga. Thử riêng vật bên 40/15/8 cm để nghe ba nhịp còi.

Chạy kiểm thử hồi quy ACC/AEB trên máy có Python 3 và GCC bằng lệnh sau. Bộ thử gọi hàm controller và bộ lọc sonar trực tiếp từ main.c, gồm xung đo thấp đơn lẻ, xác nhận Echo mới, STOP/HOLD, phanh khi vẫn đang lăn, khóa phanh qua mất tín hiệu và chốt CC.

~~~sh
python tests/test_acc_aeb.py
python tests/test_center_buzzer.py
~~~

Nếu chỉ PWM ngừng nhưng các bộ đếm task và CAN vẫn tăng, đó là trạng thái điều khiển cần giải mã, khác với treo CPU. Khi thử nếu thật sự ngừng task, ghi các bộ đếm trong adasDiagnostics, trạng thái startup và trace cuối cùng để xác định vị trí dừng. Chưa có phép đo trên board để khẳng định đã loại hết lỗi treo.

## Cơ sở thực tế

Bosch mô tả ACC Stop & Go có thể đi chậm, dừng hẳn và yêu cầu tác động ga để tiếp tục sau dừng dài. Tài liệu Volvo Queue Assist nêu tự tiếp tục sau dừng ngắn khoảng 3 giây và cần thao tác người lái khi chờ lâu hơn. Các chuyển trạng thái của mô hình dựa vào nguyên tắc đó; các mốc cm và mục tiêu 30/50 được lấy từ thiết kế người dùng.

- [Bosch Adaptive Cruise Control](https://www.bosch-mobility.com/en/solutions/assistance-systems/adaptive-cruise-control/)
- [Volvo XC60 Queue Assist](https://www.volvocars.com/en-ca/support/car/xc60/14w46/article/3ba5e843aab4cfe4c0a801e8008db80c_973e6b16aab653a6c0a801e800305c83_61031d4daa3e5dfec0a801e80191576e/)

Kiểm thử thực thi hàm nguồn đạt 81.425 trường hợp ADAS và 50.029 trường hợp liên thông ECM–ADAS. Các bài thử gồm biên 10/20/50 cm, mốc STOP 2.999/3.000 ms, ADC tăng 50/51 count, CC ga vượt 5/6 điểm duty, hủy AEB, mất dữ liệu và khởi động sau nhả phanh. Ba firmware đã liên kết cho Cortex-M3 trong giới hạn 64 KiB Flash/20 KiB RAM. BCM và C++ Cluster có bộ kiểm thử riêng; component trạng thái QML đã kiểm tra bằng Qt 5.15.2. Chưa có kết quả chạy thời gian thực trên mô hình của người dùng.

## Khi không thấy gói ADAS

Đoạn log người dùng xác nhận không lọc ID chỉ có ECM/BCM và không có 010/020/030/051. Đó là thiếu thông tin phát từ node ADAS, cần kiểm tra khởi động hoặc đường CAN trước khi kết luận FSM sai.

- Cluster hiển thị REQUESTED tối đa 500 ms khi chờ trạng thái lần đầu. Không nhận 051 thì hiển thị ADAS OFFLINE. REQUESTED không có nghĩa CC/ACC đã hoạt động.
- Nếu CAN còn dùng được nhưng kiểm tra khởi động thất bại, ADAS phát 051 dạng 04 00 00 05 20 XX 00 0E mỗi 100 ms. XX là startupError. Màn hình hiện FAULT · STARTUP.
- startupError 1 là cấu hình clock/timer/RTOS không phù hợp, 2 là IRQ bắt buộc chưa được bật, 3 là lỗi tạo đối tượng/task hoặc scheduler, 4 là lỗi HAL khi chuẩn bị/chạy ngoại vi.
- Khi không có cả khung STARTUP, xem trong Keil adasDiagnostics.startupError, ready, controlCycles, txSubmitted và hcan.ErrorCode. Kiểm tra board đã chạy đúng firmware, nguồn transceiver và dây PB8 RX/PB9 TX. Chưa có bằng chứng phân biệt lỗi firmware khởi động với mất kết nối CAN trên board của người dùng.

Phần USER CODE chuẩn hóa CAN PB8/PB9 và priority IRQ về mức 5. IRQ chưa được CubeMX bật sẽ báo startupError 2 để kiểm tra handler, không tự bật một vector có thể chưa được sinh. Chẩn đoán lỗi dùng polling theo DWT sau khi dừng task/IRQ, không dùng delay phụ thuộc tick đã tắt.

Thay đổi v4 đã được kiểm thử bằng hàm RX/control/TX thực trên máy tính và liên kết Cortex-M3. Các ngưỡng FSM và PI của v3 được giữ. Chưa có phép đo CAN/PWM/stack trên board để xác nhận đã khắc phục hoàn toàn việc node ADAS không phát.

CAN TX và SCE là IRQ tùy chọn: task TX thăm dò mailbox mỗi 5 ms, task điều khiển kiểm tra bus-off từ ESR. Không bật hai IRQ này không còn làm toàn node dừng khởi động. RX0, TIM2 và các EXTI Echo là IRQ bắt buộc của cấu hình này. Các kiểm thử v4 thực thi cả task TX bình thường khi thiếu đầu vào và vòng chẩn đoán khởi động, ngoài bộ FSM và kiểm tra chuyển quyền.
