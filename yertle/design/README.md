![Yertle 로고](https://user-images.githubusercontent.com/12387040/177182736-baa268a0-e6b8-4a5e-a758-1f791cb3d4f0.png)
<p style=" display: block;margin-left: auto;margin-right: auto;text-align:center;">
<a  href=""><img src="https://img.shields.io/badge/-.step-red?style=for-the-badge" /></a> <a href=""><img src="https://img.shields.io/badge/-.stl-yellow?style=for-the-badge" /></a> <a href=""><img src="https://img.shields.io/badge/-.iges-green?style=for-the-badge" /></a>  
</p>



<img  style=" display: block;margin-left: auto;margin-right: auto;width:400px;border: 5px solid grey;border-radius:20%;
" src="https://user-images.githubusercontent.com/12387040/177196016-99242a4f-4778-4c39-b6a1-576d3acc98ad.png">
# 원본 Yertle 설계: 부품, 배선, 조립

**한국어** · [English](README.en.md)

> 원본 Yertle의 부품 목록과 조립 안내이다. 백구 1호기는 몸통 설계를 따르지만 서보와 다리는 다르다. 백구가 산 부품은 [하드웨어 안내](../../hardware/README.md)에 있다.

## 목차
<p  style=" display: block;margin-left: auto;margin-right: auto;text-align:center;">
<a href="#3d-프린팅-부품">3D 프린팅 부품</a><br>
<a href="#부품-목록">부품 목록 (BOM)</a><br>
<a href="#전자-부품">전자 부품</a><br>
<a href="#조립">조립</a><br>
</p>

- - -

<br>


# 3D 프린팅 부품
PLA나 ABS로 출력할 수 있다. 출력판이 150x150mm 이상인 프린터가 필요하다. 원작자의 <b>Ender 3 Pro</b>로 모든 부품을 출력하는 데 약 2주(하루 5-10시간)가 걸렸다. 부품 대부분은 원래 SpotMicro 부품과 호환된다.

<br>

### 외장


| 부품 | 수량 | 파일 | 참고 |
| ------------- | ------------- | -------------                    | ---------- |
| 위 외장 (Top Shell) | 1        | [링크](STL/Shell/Top_Shell.stl)     | 보조 색으로 출력  |
| 아래 외장 (Bottom Shell) | 1     | [링크](STL/Shell/Bottom_Shell.stl)     |보조 색으로 출력 |
| 앞 외장 (Front Shell) | 1       | [링크](STL/Shell/Front_Shell.stl)      |보조 색으로 출력  |
| 뒤 외장 (Back Shell) | 1        | [링크](STL/Shell/Back_Shell.stl)     | 보조 색으로 출력 |



<br>

### 몸통 뼈대
| 부품 | 수량 | 파일 | 참고 |
| ------------- | ------------- | -------------                    | ---------- |
| 안쪽 어깨 뼈대 (Inner Shoulder Frame) | 2        | [링크](STL/Frame/Inner_Shoulder_Frame.stl)     |  서포트 없이|
| 바깥쪽 어깨 뼈대 (Outer Shoulder Frame) | 2        | [링크](STL/Frame/Outer_Shoulder_Frame.stl)     |  서포트 없이|
| 위쪽 어깨 뼈대 (Upper Shoulder Frame) | 2        | [링크](STL/Frame/Upper_Shoulder_Frame.stl)     |  서포트 없이|
| 아래쪽 어깨 뼈대 (Lower Shoulder Frame) | 2        | [링크](STL/Frame/Lower_Shoulder_Frame.stl)     |  서포트 없이|
| 왼쪽 서보 고정부 (Left Servo Mount) | 2        | [링크](STL/Frame/Left_Servo_Mount.stl)     |  서포트 없이|
| 오른쪽 서보 고정부 (Right Servo Mount) | 2        | [링크](STL/Frame/Right_Servo_Mount.stl)     |  서포트 없이|
| 서보 고정부 위 브래킷 (Servo Mount Top Bracket) | 4        | [링크](STL/Frame/Servo_Mount_Top_Bracket.stl)     |  서포트 없이|
| 몸통 옆 보 (Side Body beam) | 2        | [링크](STL/Frame/Side_Body_Beam.stl)     |  서포트 없이|
| 전자 부품 장착판 (Electronics Mounting Plate) | 1        | [링크](STL/Frame/Electronics_Mounting_Plate.stl)     |  서포트 없이|


<br>

### 다리
| 부품 | 수량 | 파일 | 참고 |
| ------------- | ------------- | -------------                    | ---------- |
| 안쪽 정강이 (Inner Tibia) | 4       | [링크](STL/Legs/Inner_Tibia.stl)     | |
| 바깥쪽 정강이 (Outer Tibia) | 4       | [링크](STL/Legs/Outer_Tibia.stl)     | |
| 허벅지 (Femur) | 4       | [링크](STL/Legs/Femur.stl)     | |
| 허벅지 서보 연결부 (Femur Servo Connector) | 4       | [링크](STL/Legs/Femur_Servo_Connector.stl)     | 채움을 높게|
| 왼쪽 어깨 (Left Shoulder) | 2       | [링크](STL/Legs/Left_Shoulder.stl)     |  보조 색으로 출력 |
| 오른쪽 어깨 (Right Shoulder) | 2       | [링크](STL/Legs/Right_Shoulder.stl)     |  보조 색으로 출력 |
| 짧은 링크 (Short Link) | 4        | [링크](STL/Legs/Short_Link.stl)     |   |
| 긴 링크 (Long Link) | 4        | [링크](STL/Legs/Long_Link.stl)     |  |

- - -

<br>
<br>







# 부품 목록
| 부품 | 수량 | 가격 (원작자 기록) | 구매처 | 참고 |
| ------------- | ------------- | ------------- | ------------- | ---------- |
| PLA           | 1Kg           | £19           |    --    | ABS나 PETG도 가능 |
| SPT Servo SPT5435LV-180W 35KG   | 12            | £162.36           |    [링크](https://uk.banggood.com/SPT-Servo-SPT5435LV-180W-35KG-Large-Torque-Waterproof-Metal-Gear-Digital-Servo-For-RC-Robot-RC-Car-p-1577514.html?cur_warehouse=CN)       | 15Kg/cm 이상이어야 함|
| M3 나사, 너트, 와셔 | x100           | £10           |    [링크](https://amzn.eu/d/dV1QDNL)       | |
| MPU9250           | 1          | £5           |    [링크](https://www.aliexpress.com/item/1005004573086760.html?_randl_currency=GBP&_randl_shipto=GB&src=google&aff_fcid=41e9a88704994d1e86bda6bb583acc20-1664268874913-07892-UneMJZVf&aff_fsk=UneMJZVf&aff_platform=aaf&sk=UneMJZVf&aff_trace_key=41e9a88704994d1e86bda6bb583acc20-1664268874913-07892-UneMJZVf&terminal_id=cc80addd062b4558acb523f516ecdfe3&afSmartRedirect=y)       | 선택. 다른 IMU를 써도 됨 |
| ESP32s         | 1           | £5           |    [링크](https://www.google.com/search?q=esp32&rlz=1C1ONGR_en-GBGB992GB992&sxsrf=ALiCzsZepGPdGmADGOMSWxNcJFkwf7XaaA:1664268995462&source=lnms&tbm=shop&sa=X&ved=2ahUKEwjx0qOSzbT6AhUGQEEAHVDBAJ0Q_AUoAXoECAEQAw&biw=1918&bih=1039&dpr=1#spd=12019570854939482759)       | |
| (Raspberry Pi 4B)          | 1           | £50           |    [링크](https://www.aliexpress.com/item/1005003952938315.html?_randl_currency=GBP&_randl_shipto=GB&src=google&aff_fcid=93340942133e48be85abe7f52b6806cc-1664269060030-06205-UneMJZVf&aff_fsk=UneMJZVf&aff_platform=aaf&sk=UneMJZVf&aff_trace_key=93340942133e48be85abe7f52b6806cc-1664269060030-06205-UneMJZVf&terminal_id=cc80addd062b4558acb523f516ecdfe3&afSmartRedirect=y)       | 선택. 대신 다른 기기로 원격 조종 가능  |
| PCA9685 서보 드라이버 | 1          | £4           |    [링크](https://www.aliexpress.com/item/32469378576.html)       |  |
| 7.4V 2S 5000mAh 50C LiPo 배터리 | 1          | £30           |    [링크](https://amzn.eu/d/aaM0lUO)       | 무게나 비용을 줄이려면 더 작아도 됨 |
| SBEC 6V 20A | 1          | £20           |    [링크](https://hobbyking.com/en_us/yep-20a-hv-2-12s-sbec-w-selectable-voltage-output.html)       | |
| 소형 볼 베어링 5x16x5mm | 4       | £3           |    [링크](https://www.ebay.co.uk/itm/394185642290)       | |
| 깊은 홈 볼 베어링 25x37x7mm | 4       | £9           |    [링크](https://www.ebay.co.uk/itm/124120979478?epid=28035077387&hash=item1ce62fd816:g:cFUAAOSwLIpecLPR&amdata=enc%3AAQAHAAAAoJQoreVPvkWQ1gBh%2BOiPX1BWv05VSyL1pl9tQdsAMxZgJpJy4VTnTr8%2FFW2Lc1HVPLfch2ZJOFeOUIk4bIO2sfl6UDS7BsWbrD1v%2FezQYY4piy8ZhrTNoDw9nbt2n5SiaKVdgnSBgNqcgfzRdbGnj1Rv5Upv%2BuIMloVQOwavfwL49OHsQkgJsVfjAYSDVTHPxfONGwidwoZPiBFLtdgP7Y0%3D%7Ctkp%3ABk9SR86nvuPvYA)       |  |
| RS PRO 소형 볼 베어링 3x13X5mm | 8       | £9           |    [링크](https://www.ebay.co.uk/itm/304258710252?hash=item46d73b7aec:g:1WgAAOSwN~diUTBF&amdata=enc%3AAQAHAAAA4MGsR1psd92dUbvi4uHqMovMcbwXkh60NkWrsxgDQwXE2ettVy3sRi06LdoH5GBpoeM5Cc8ZuFnVI%2FbDqjkIWDoJffTqNEaTuTT02iQpRbWgJfKlg40Au4fUKTzynHB1E06rH5l1GCRUwc7xX4DnbQJkWerMiaJ6p5PFRTmi6fyV7SR6fOJ7FqH0z15FvirmQwTeqKmuHMKNRwz9hVBz8YJcXFiOINyJY0kNHxLLChojPMEPEurdXzcUGjc%2BmnIiACosQf11Xao4XNSpDN41hqhKW8MqvSz75tE6T5SOFBDj%7Ctkp%3ABFBMvLDC4-9g)       |  |
| 25T 금속 원형 서보 혼 | 4       | £5           |    [링크](https://amzn.eu/d/hwdEX03)       |  |
| 25T 금속 팔 모양 서보 혼 | 4       | £5           |    [링크](https://www.amazon.co.uk/N-Aluminum-Clamping-Steering-Crawler/dp/B08V4NP2JT/ref=sr_1_11?keywords=servo+arm&qid=1664269419&qu=eyJxc2MiOiI0LjQ4IiwicXNhIjoiNC4xNyIsInFzcCI6IjIuODcifQ%3D%3D&sr=8-11)       |  |
| 슬리브 베어링 안지름 3mm x 바깥지름 5mm x 길이 5mm | 32       | £15           |    [링크](https://amzn.eu/d/bPWGEY8)       |  |
<br>


<br>
<br>

# 전자 부품

ESP-32s 마이크로컨트롤러와 Raspberry Pi 4 보드 컴퓨터로 제어한다. ESP만으로도 동작하지만, 그때는 WiFi가 되고 python3를 돌릴 수 있는 컴퓨터나 휴대폰이 필요하다. 아래 그림은 전체 전자 연결과 배선이다. 전류·전압 센서는 선택이다.

![Yertle 전자 연결 그림](https://user-images.githubusercontent.com/12387040/177245145-c20d1fc6-862a-4f38-909a-6146b7b7e857.png)
  

<br>
<br>

# 조립

<br>

## 1단계
전자 부품을 장착판에 달고 배선한다. SBEC와 배터리는 케이블 타이로 고정할 수 있다. 원작자는 보통 IMU까지 올린 전용 Pi HAT을 납땜해 ESP를 Pi 위에 연결한다.

![조립 사진](https://user-images.githubusercontent.com/12387040/177247846-cfc5c834-6e8b-4745-9d76-c606543bca5a.png)

<br>

## 2단계
안쪽 서보와 전자 부품을 넣어 뼈대를 조립한다.

![조립 사진](https://user-images.githubusercontent.com/12387040/177248519-6b8e5d40-a18e-4a59-8405-390a05a6b0cd.png)
<br>

## 3단계
다리를 조립한다.

![조립 사진](https://user-images.githubusercontent.com/12387040/177250145-c5ee9356-0b25-4144-842c-df5e74f91844.png)

<br>

## 4단계
전자 부품을 연결하고 서보 영점을 맞춘다 (다리를 달기 전에).

![조립 사진](https://user-images.githubusercontent.com/12387040/177250740-7c5629e7-9cad-4e7b-aead-6a167f0438b3.png)

<br>

## 5단계
다리와 외장을 단다.

<img  align="center"  style=" display: block;margin-left: auto;margin-right: auto;width:400px;border: 5px solid grey;border-radius:20%;" src="https://user-images.githubusercontent.com/12387040/177191503-e122d730-9d83-4a72-aaf7-d9e7b08e673a.gif">
