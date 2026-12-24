# Vertex Mission Development Status

Updated: 2026-12-24

## Project scope

Vertex는 UBICOMP Lab의 연구용 12S 헥사 드론 프로젝트다. PX4와 ROS 2를 기반으로 자동 경로비행, 차량 탐지, 운영자 승인, 차량 중심 원형비행, 멀티센서 데이터 수집을 연결한다.

## Implemented mission workflow

1. 사전 설정 경로 자동 비행
2. 비행 중 차량 탐지
3. 웹 대시보드에 승인 버튼 표시
4. 운영자 승인 후 차량 좌표 계산
5. 차량 좌표를 중심으로 원형비행
6. 원형비행 중 Velodyne LiDAR와 Intel RealSense D455 데이터 수집

운영자 승인을 차량 중심 비행으로 전환하는 게이트로 사용한다. 대시보드에는 원형 비행 승인, 따라가기 승인, 무시, 임무 복귀, 드론 정지(Hold) 제어가 노출되어 있다.

## Platform

- 연구용 12S 헥사 드론 Vertex
- Pixhawk 5X / PX4
- Raspberry Pi 5 / Ubuntu 24.04 / ROS 2 Jazzy
- Micro XRCE-DDS / UART
- Intel RealSense D455
- Velodyne Puck LITE
- ROS 2 기반 웹 대시보드

## Dashboard-observed state (2026-12-24)

실행 중인 http://192.168.0.37:8080/ 화면에서 다음 상태를 확인했다.

- Raspberry Pi 호스트명: ubicomp-desktop
- CPU: 1%
- 1분 평균 부하: 0.18 / 4코어
- 온도: 48.5 °C
- 메모리: 13% / 7.8 GB
- 현재 PX4: 연결 안 됨 (당시 Pixhawk 전원 미인가 상태)
- D455 영상 패널: RGB 640 × 480, YOLOv8n + ByteTrack
- Velodyne 패널: Velodyne Puck LITE
- 당시 라이다 표시: 라이다 데이터 없음, 화면에서 lidar/start-velodyne.sh 실행 여부를 안내
- 차량 좌표 계산, 원형 비행, 발견 시 정지, 짐벌 제어, 차량 추적 기능이 별도 스위치로 구성됨
- 원형 비행 설정: 반경 5~20 m, 속도 0.5~3 m/s, 바퀴 수 1~3, 시계/반시계 방향, 비행 높이 설정
- 차량 미션 패널: 차량 좌표, 수평 거리, 좌표 퍼짐/표본, 차량 속도, 드론 높이와 승인·복귀·Hold 상태를 표시

## Recorded data observed on dashboard

대시보드 녹화 목록에서 다음 기록을 확인했다.

| 시작 시각 | 길이 | 크기 | 기록 데이터 |
|---|---:|---:|---|
| 2026-12-24 15:08:56 | 2:56 | 747 MB | 컬러 2,481장, 라이다 1,677장, 드론 자세 |
| 2026-12-24 14:55:41 | 6:30 | 2.1 GB | 컬러 5,499장, 뎁스 5,367장, 라이다 3,733장, 드론 자세 |
| 2026-12-24 14:49:20 | 5:16 | 1.4 GB | 컬러 4,503장, 라이다 3,043장, 드론 자세 |
| 2026-12-24 14:27:45 | 6:29 | 1.8 GB | 컬러 5,590장, 라이다 3,761장, 드론 자세 |
| 2026-12-24 02:22:18 | 0:14 | 80 MB | 컬러 207장, 뎁스 200장, 라이다 138장 |
| 2026-12-24 02:18:42 | 0:08 | 40 MB | 뎁스 113장, 라이다 77장 |

대시보드에는 MCAP 원본 다운로드 링크가 제공되며, 일부 최신 기록에는 드론 자세 데이터가 함께 기록된 것으로 표시된다. 이 목록은 실제 웹 화면에서 관찰한 값이며, MCAP 내부 메시지와 타임스탬프를 직접 파싱한 결과는 아니다.

## Sensor and service checks

- Velodyne 원시 패킷 약 9.915 Hz, PointCloud 약 8.3–8.7 Hz 관측 이력.
- D455 depth stream 약 28–29 Hz 확인 이력.
- YOLO 동시 실행 시 PointCloud 처리량 저하가 보고되어 재현 및 정량 분석이 필요하다.
- vertex-web.service가 enabled 및 active (running) 상태로 등록됐다.
- 웹 대시보드에는 전원 끄기, 녹화 시작/중지, 원본 MCAP 다운로드, 녹화 목록 관리 기능이 노출되어 있다.
- 이번 확인 시점에는 Pixhawk가 연결되지 않아 PX4 상태 값은 표시되지 않았다.

## Current maturity

### Implemented or visibly integrated

- 자동 경로비행 흐름
- 차량 탐지 및 대시보드 표시
- 운영자 승인 기반 미션 전환
- 차량 좌표 계산 흐름
- 차량 중심 원형비행 설정 및 승인 UI
- Velodyne / D455 데이터 녹화
- 컬러·뎁스·라이다 MCAP 기록 및 다운로드
- 웹 대시보드 자동 실행 서비스

### Verification still required

- 실제 소스코드 기준 좌표 계산 알고리즘과 좌표계 변환식
- 승인 버튼 이후 PX4 명령 전달 경로
- 원형비행 궤적 오차와 고도 유지 오차
- 센서 간 시간 동기화와 데이터 누락 여부
- 전체 임무의 실기체 반복 검증 및 비행 로그 정리
- YOLO와 PointCloud 동시 처리 성능 개선
- 재부팅 후 vertex-web.service 자동 실행 검증

## Evidence scope

이 문서는 사용자가 제공한 구현 현황과 2026-12-24 웹 대시보드 화면에서 직접 관찰한 상태·녹화 목록을 구분해 기록한다. 이번 작업에서는 Codex 실행 환경의 네트워크 제한으로 Raspberry Pi의 SSH 터미널과 원격 소스 파일을 직접 읽지 못했다. 따라서 좌표 계산과 비행 제어의 세부 알고리즘은 소스코드 검토 전까지 확정하지 않는다.
