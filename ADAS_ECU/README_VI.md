# ADAS ECU cho project CubeMX của bạn

Giao thức điều khiển hiện tại dùng 020 hai byte và 021 hai byte. Xem [PROTOCOL_CAN.md](../PROTOCOL_CAN.md) để nạp cùng phiên bản ECM/BCM và thử CC, ACC, AEB.

Chép `Core/Src/main.c` của gói này vào đúng `Core/Src/main.c` trong project **ADAS** bạn vừa Generate. Bản này dựa trên chính `main.c` bạn gửi và đặt phần ứng dụng trong các vùng `USER CODE`. Keil đã có mục `main.c` nên bạn chỉ cần lưu file, mở project ADAS rồi chọn **Rebuild all target files**. Các mục build do CubeMX tạo tiếp tục dùng từ project của bạn, gồm `freertos.c`, `cmsis_os.c`, `stm32f1xx_it.c`, `stm32f1xx_hal_msp.c`, `stm32f1xx_hal_timebase_tim.c`, kernel, startup và port FreeRTOS.

Giữ **Project Manager → Code Generator → Keep User Code when re-generating** khi Generate lại. Nếu CubeMX báo cấu hình khác hoặc bạn đổi tên một task, đối chiếu `main.c` mới với phần `USER CODE` tương ứng trước khi build. [Hướng dẫn STM32CubeMX](https://dev.st.com/stm32cube-docs/stm32cubemx/6.18.1/en/docs/markup/CubeMX_UserManual/chapters/04_4_stm32cubemx_user_interface.html#project-manager-view).

## Kiểm tra cấu hình trong project

| Tín hiệu | Chân | CubeMX |
|---|---|---|
| CAN RX | PB8 | `CAN_RX`, bật remap CAN1 |
| CAN TX | PB9 | `CAN_TX`, alternate function push-pull |
| Siêu âm trái | PA0 Trig, PA1 Echo | PA0 Output, PA1 EXTI1 |
| Siêu âm trước | PB10 Trig, PB11 Echo | PB10 Output, PB11 EXTI11 |
| Siêu âm phải | PA2 Trig, PA3 Echo | PA2 Output, PA3 EXTI3 |

Ba Trig dùng Output Push Pull, mức ban đầu Low. Ba Echo dùng ngắt **cả cạnh lên lẫn cạnh xuống**, Pull-down, và cần hạ mức xuống 3,3 V nếu module xuất Echo 5 V. Nối PB8 với RXD và PB9 với TXD trên transceiver. `HAL_CAN_MspInit()` trong `stm32f1xx_hal_msp.c` phải cấu hình GPIOB và chọn remap PB8/PB9, thường thấy macro `__HAL_AFIO_REMAP_CAN1_2()`. Các node khác có thể dùng PA11/PA12 trên MCU của chúng vì chúng giao tiếp trên cùng CANH/CANL. [RM0008, mục AFIO_MAPR và CAN_REMAP](https://www.st.com/resource/en/reference_manual/rm0008-.pdf#page=185).

**TIM2 → Internal Clock Division (CKD) → No Division** là cách CubeMX hiển thị `TIM_CLOCKDIVISION_DIV1`. File bạn gửi đang để `DIV2`. Hai lựa chọn cho cùng tốc độ đếm trong cách dùng này vì CKD đặt clock lấy mẫu bộ lọc, còn tốc độ của `CNT` do clock đầu vào và `PSC` quyết định. Giữ TIM2 ở **Internal Clock**, đếm Up, period `65535`, channel 1–4 Disable trong CubeMX. Mã ADAS dùng CC1/CC2 làm sự kiện compare nội bộ để hạ Trig và phát hiện timeout. Các chân vẫn là GPIO/EXTI. TIM4 làm tick HAL, SysTick làm tick FreeRTOS. [RM0008, mục TIMx_CR1 và TIMx_PSC](https://www.st.com/resource/en/reference_manual/rm0008-stm32f103xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=404).

File `main.c` bạn gửi đang dùng HSE 8 MHz, PLL ×2, HCLK/PCLK1 16 MHz. Phần ứng dụng tính lại prescaler theo clock thực tế lúc khởi động để khớp với các node trước.

| Cấu hình clock | CAN với BS1=2 TQ, BS2=1 TQ, SJW=1 TQ | TIM2 |
|---|---|---|
| HCLK 16 MHz, APB1 /1 | CAN prescaler `32` → 125 kbit/s | PSC `15` → 1 µs mỗi tick |
| HCLK 72 MHz, APB1 /2 | CAN prescaler `72` → 125 kbit/s | PSC `71` → 1 µs mỗi tick |

Trong CubeMX bật **EXTI1**, **EXTI3**, **EXTI15_10**, **TIM2 global**, **CAN RX0/USB LP**, **CAN TX/USB HP** và **CAN SCE** ở mức **5/0**, grouping 4 bit preemption. Bật sinh handler tương ứng trong tab **NVIC → Code generation**. `stm32f1xx_it.c` cần gọi `HAL_TIM_IRQHandler(&htim2)` khi vào ngắt TIM2, `HAL_GPIO_EXTI_IRQHandler()` cho từng chân Echo và `HAL_CAN_IRQHandler(&hcan)` cho các vector CAN. Ứng dụng nhận callback HAL rồi báo sự kiện cho task. [Quy tắc ưu tiên ISR của FreeRTOS trên Cortex-M](https://ecos.freertos.org/Documentation/02-Kernel/03-Supported-devices/04-Demos/ARM-Cortex/RTOS-Cortex-M3-M4).

Trong **FreeRTOS** giữ CMSIS_V1, dynamic allocation, `heap_4`, tick 1000 Hz, tick 32 bit, task notifications Enabled, `INCLUDE_vTaskSuspend = 1` và `LIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`. Giá trị heap đã hướng dẫn là `TOTAL_HEAP_SIZE = 10240` byte. Nếu muốn theo dõi số word stack còn trống của từng task, bật `INCLUDE_uxTaskGetStackHighWaterMark`; khi tắt, trường `stackFreeWords` không cập nhật. `StartCanTxTask` là task duy nhất gửi CAN. Khai báo mutex do CubeMX tạo được giữ trong `main.c`. TIM3 và PC13 có sẵn trong file bạn gửi và được để dành cho cấu hình của bạn.

## Năm task và giao thức

CubeMX tạo năm task CMSIS_V1 và khởi động scheduler bằng `osKernelStart()`. `StartCanRxTask` giải mã CAN, `StartAdasTask` chạy máy trạng thái CC/ACC/AEB, `StartSonarTask` đo và lọc khoảng cách, `StartCanTxTask` sở hữu việc gửi CAN, `StartMonitorTask` theo dõi hoạt động. ISR ghi cạnh Echo, chuyển dữ liệu CAN vào queue hoặc báo sự kiện. Phần tính khoảng cách và quyết định điều khiển nằm trong task.

CAN standard 11 bit, 125 kbit/s. Gói khoảng cách `0x030` mang **6 byte**, theo thứ tự trái, trước, phải. Mỗi cặp `[level, cm]` dùng mức 0 cho trên 50 cm, mức 3 cho trên 20–50 cm, mức 2 cho trên 10–20 cm và mức 1 cho tối đa 10 cm. Cặp `FF FF` báo timeout, lỗi hoặc mẫu quá hạn.

| ID | Hướng | Payload |
|---|---|---|
| `0x021` | ECM → ADAS/BCM/Cluster | `[rpm/10, speed_kmh]` |
| `0x070` | ECM → ADAS/BCM/Cluster | `[fuel_pct,coolant_C,adc_lo,adc_hi,physical_brake,duty_pct,pedal_duty_pct,flags]` |
| `0x050` | BCM → ADAS/ECM | Bit 0 ACC, bit 1 CC, bit 2 AEB |
| `0x010` | ADAS → ECM/BCM | `[brake]` |
| `0x020` | ADAS → ECM | `[rpm/10, speed_kmh]` mục tiêu; FF FF trả quyền về ga |
| `0x030` | ADAS → BCM | `[L_level,L_cm,F_level,F_cm,R_level,R_cm]` |
| `0x051` | ADAS → BCM/Cluster | `[version,CC,ACC,AEB,flags,set_kmh,target_kmh,reason]` |

ECM dùng lệnh 020 để chọn ADC ga hoặc mục tiêu CC/ACC. Phanh chân trong 070 được BCM dùng để hủy giữ tốc độ. Nạp ECM, BCM và ADAS cùng phiên bản giao thức này. 051 version 4 báo trạng thái cho Cluster và hủy lựa chọn cho BCM khi AEB hoặc người lái tăng ga hủy CC. ECM nhận lệnh trực tiếp qua 020.

## Chạy thử trên mô hình

1. Rebuild target ADAS. Nếu đường dẫn port FreeRTOS lỗi trên Compiler 6, kiểm tra **Include Paths** và **Misc Controls** ở cả target và nhóm Middlewares. Mỗi target build một `port.c` cùng thư mục với `portmacro.h` đúng phiên bản kernel.
2. Nạp firmware, mở Watch `adasDiagnostics`. Xem `startupError` để dò khởi động, `controlCycles` để xác nhận scheduler, `rxAccepted` và `canErrors` để kiểm tra bus, `sonarTimeouts` để kiểm tra ba Echo.
3. Khi đo trên bàn thử, dịch vật qua các khoảng 60, 40 và 15 cm. Xem cặp byte của đúng cảm biến trên `0x030`, rồi thử rút Echo để nhận `FF FF`. Kết nối thêm node hoặc CAN adapter ở chế độ có ACK khi đo frame thực trên bus.
4. Xác nhận ECM gửi `0x021` DLC 2 và `0x070` DLC 8, BCM gửi `0x050`. Thử bật CC và nhấn phanh chân để kiểm tra hủy giữ tốc độ. Thử ACC với vật phía trước và xem target `0x020`. Thử AEB với vật đến gần khi mô hình báo đang di chuyển và kiểm tra cờ trạng thái cùng `0x010`.

| `startupError` | Kiểm tra trong Keil hoặc CubeMX |
|---:|---|
| 0 | Chưa ghi lỗi ứng dụng khi khởi động. Xem `ready` và `controlCycles` để xác nhận CAN và task đã chạy. |
| 1 | Kiểm tra tick 1000 Hz, clock APB1, CAN Normal/BS1/BS2/SJW và TIM2 đếm lên với ARR 65535. |
| 2 | Kiểm tra đủ bảy IRQ trong bảng cấu hình và priority grouping 4:0. |
| 3 | Kiểm tra heap, kết quả tạo queue/mutex/task, hoặc scheduler trả về. |
| 4 | HAL báo lỗi khi thiết lập compare, cập nhật CAN, cấu hình filter hoặc khởi động CAN/TIM2. |
| 5 | Kiểm tra remap CAN1, chế độ chân PB8/PB9 và clock AFIO/GPIOB trong MSP. |

Đã đối chiếu `main.c` với file bạn gửi ngoài các vùng `USER CODE`, kiểm tra cú pháp với header STM32F1 HAL/CMSIS/FreeRTOS 10.3.1, chạy lại bộ kiểm thử logic trên máy tính và mô phỏng cấu hình khởi động ở 16/72 MHz. Bộ file đã gửi chỉ có `main.c`, vì vậy cần xác nhận các handler và remap trong project của bạn. Kết quả kiểm thử trên máy tính chưa bao gồm bước link bằng Keil hoặc đo trên board.

Nếu không thấy 010/020/030/051 trên candump không lọc, kiểm tra adasDiagnostics.startupError, ready, controlCycles và txSubmitted trong Keil. Bản này báo FAULT · STARTUP qua 051 nếu CAN còn hoạt động. CAN TX và CAN SCE là IRQ tùy chọn, RX0/TIM2/EXTI Echo vẫn cần được CubeMX sinh handler và bật. Cluster chuyển REQUESTED sang ADAS OFFLINE sau 500 ms nếu không nhận được trạng thái.
