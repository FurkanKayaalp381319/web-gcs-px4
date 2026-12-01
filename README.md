# Web-GCS — PX4-SITL & Gazebo Web Tabanlı Yer Kontrol İstasyonu

Bu proje, **PX4-SITL** ve **Gazebo Classic** simülatörleri için geliştirilmiş web tabanlı bir Yer Kontrol İstasyonu (**Web-GCS**) arayüzüdür.

## Özellikler
- **İnteraktif Harita (Leaflet / OpenStreetMap):** Chobani Stadyumu (Kadıköy / İstanbul) başlangıç konumu ve Gazebo `baylands` zemin sınır göstergesi
- **Otonom Rota Planlayıcı:** Harita üzerinden waypoint ekleme, iniş noktası (`LAND`) belirleme ve piste dönüş (`RTL`)
- **Otomatik Gazebo Başlatma:** Web arayüzünden görev başlatıldığında `iris_fpv_cam` + `baylands` simülasyonunu otomatik başlatır
- **Hız ve İrtifa Kontrolü:** PX4 `MPC_XY_VEL_MAX`, `MPC_XY_CRUISE`, `MIS_TAKEOFF_ALT` ve `RTL_RETURN_ALT` parametrelerini arayüzden sınırlandırma
- **Canlı Drone FPV Kamerası:** Gazebo `UDP:5600` H.264 akışını GStreamer ile web arayüzünün sol alt köşesinde canlı yayınlama

## Gereksinimler
- Ubuntu Linux + PX4-Autopilot (Gazebo Classic SITL)
- Python 3.8+
- `pymavlink`
- `gstreamer1.0-tools` (`gst-launch-1.0`)

## Kurulum ve Çalıştırma
```bash
pip3 install pymavlink
python3 server.py
```

Sunucu başladıktan sonra tarayıcınızdan **`http://localhost:8080`** adresine gidin.
*(Not: Bu uygulama yerel bilgisayarınızdaki PX4/Gazebo simülasyonuyla haberleşen yerel bir yer kontrol istasyonudur.)*
