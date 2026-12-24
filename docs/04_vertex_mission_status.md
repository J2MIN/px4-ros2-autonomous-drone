# Vertex Mission Development Status

Updated: 2026-12-24

## Implemented workflow (developer-reported)

1. 사전 설정 경로 자동 비행
2. 비행 중 차량 탐지
3. 웹 대시보드 승인 버튼 표시
4. 운영자 승인 후 차량 좌표 계산
5. 차량 좌표 중심 원형비행
6. 원형비행 중 Velodyne VLP-16 및 Intel RealSense D455 데이터 수집

## Platform

- 연구용 12S 헥사 드론 Vertex (Trail Guard와 별개)
- Pixhawk 5X / PX4
- Raspberry Pi 5 / Ubuntu 24.04 / ROS 2 Jazzy
- Micro XRCE-DDS, UART, 웹 대시보드

## Sensor and service checks

- Velodyne 원시 패킷 약 9.915 Hz, PointCloud 약 8.3–8.7 Hz 관측 (별도 CLI 측정).
- D455 depth stream 약 28–29 Hz 확인 이력.
- YOLO 동시 실행 시 PointCloud 처리량 저하가 보고됨. 재현 및 정량 분석 필요.
- vertex-web.service 등록 및 enabled/active 상태 확인. 재부팅 후 검증 결과는 미기록.

## Next steps

- 실제 소스코드 기반 좌표 계산 및 제어 인터페이스 문서화
- 전체 시나리오 실기체 검증 범위와 비행 로그 정리
- 센서 동시 처리 성능, 데이터 누락 및 시간 동기화 검증
- 승인 처리와 비행 안전 상태 전환 검증

## Evidence scope

최신 기능 구현 현황은 개발자 보고 및 대화 중 제공된 터미널 출력에 근거한다. 원격 소스코드와 통합 비행 로그는 이번 문서 작성에서 직접 검토하지 않았다. 구현 완료와 실기체 검증 완료를 구분한다.
