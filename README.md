# AGV – PLC Haberleşme ve Arayüz Simülasyonu (Modbus TCP)

TEKNOFEST Sanayide Robotik Uygulamalar – Otonom Forklift (AGV) yazılım ödevi.
Fabrika otomasyon sistemini (PLC) ve otonom forkliftin (AGV) görev/kapı haberleşmesini aynı bilgisayarda
**Modbus TCP** (`pymodbus`) ile simüle eden iki bağımsız Python programı içerir. (Ödevin **bonus** maddesi uygulanmıştır.)

**Öne çıkanlar:** 3 denemeli kapı izni mantığı · canlı saha haritası · iki yönlü heartbeat/watchdog ·
CSV kayıt ve istatistik paneli · otomatik testler (pytest) · komut satırı ayarları

## Ekran Görüntüleri

**Normal akış:** Kapı izni alındı, AGV kapıdan geçip bırakma noktasına (D2) gidiyor.

![Normal akış](docs/normal.png)

**Kapıda izin bekleme:** AGV kapı önünde durur, sarı rozet ve kalan süre görünür (deneme 1/3).

![Kapıda izin bekleme](docs/kapi-bekleme.png)

**Yeniden deneme:** İlk istek yanıtsız kaldı (zaman aşımı), 2. denemede izin alındı ve görev tamamlandı. Mesaj geçmişinde her adım zaman damgalı görünür.

![Yeniden deneme](docs/yeniden-deneme.png)

**Hata durumu:** Üç denemede de izin gelmedi; AGV `HR[3]=99` yazıp güvenli şekilde durdu ve "AGV Sıfırla" bekliyor.

![Hata durumu](docs/hata.png)

## İçindekiler

1. [Proje Özeti ve Mimari](#1-proje-özeti-ve-mimari)
2. [Holding Register Haritası](#2-holding-register-haritası)
3. [Kurulum ve Çalıştırma](#3-kurulum-ve-çalıştırma)
4. [Haberleşme Mesajları Tablosu](#4-haberleşme-mesajları-tablosu)
5. [Mesaj Akış Şemaları](#5-mesaj-akış-şemaları)
6. [Ek Özellikler](#6-ek-özellikler)
7. [Testler](#7-testler)
8. [Tasarım Kararları](#8-tasarım-kararları)
9. [Bilinen Sınırlar ve Geliştirme Fikirleri](#9-bilinen-sınırlar-ve-geliştirme-fikirleri)
10. [Dosya Yapısı](#10-dosya-yapısı)

## 1. Proje Özeti ve Mimari

```
┌────────────────────────┐   Modbus TCP (127.0.0.1:5020)   ┌────────────────────────────┐
│ factory_plc.py         │◄───────────────────────────────►│ agv_robot.py               │
│ Sahte fabrika PLC'si   │  Holding Register okuma/yazma   │ AGV (istemci) + Tkinter UI │
│ Modbus TCP SUNUCU      │                                 │ Modbus TCP İSTEMCİ         │
└────────────────────────┘                                 └────────────────────────────┘
```

- **`factory_plc.py`**: Register bankasını tutan Modbus TCP sunucusu. Ayrıca gerçek bir PLC programı gibi 100 ms'lik
  tarama döngüsünde çalışan mantığı vardır: boştayken rastgele görev atar, kapı isteğine 3–8 sn sonra izin verir,
  zaman zaman yanıtsız kalır, görev bitince registerları sıfırlar. Karar mantığı (`PlcLogic`) ağdan bağımsızdır, bu yüzden test edilebilir.
- **`agv_robot.py`**: Modbus TCP istemcisi. Arka plan iş parçacığında (`threading`) durum makinesini çalıştırır;
  Tkinter arayüzü yalnızca bir olay kuyruğunu okur, bu yüzden ağ gecikmeleri arayüzü dondurmaz.

### Neden Modbus TCP? (Ham TCP/JSON yerine)

- **Endüstriyel determinizm:** Mesaj biçimi sabittir (belirli adres, 16 bit değer). JSON'daki alan adı, alan sırası,
  ayrıştırma hatası veya mesajın parçalı gelmesi gibi belirsizlikler yoktur.
- **Register tabanlı haberleşme:** PLC dünyası durumu "registerlarda tutulan değerler" olarak modeller. Görev, kapı izni
  ve AGV durumu doğrudan birer register olduğu için PLC ile entegrasyon, sahadaki gerçek bir PLC'ye çok yakındır.
- **Standart ve yaygın:** Çoğu PLC ve SCADA aracı Modbus TCP konuşur; özel protokol yazmak gerekmez.
- **Durum tabanlı kontrol:** Mesaj kaybolsa bile register değeri yerinde durur; AGV tekrar okuyarak güncel durumu görür.
- **Bilinen sınırlar:** Modbus istemci–sunucu (sorgulama) modelidir; sunucu istemciye kendiliğinden mesaj gönderemez.
  Bu yüzden AGV, PLC'yi periyodik olarak okur (polling). Kapı isteğinde yeniden denemeyi ayırt edebilmek için
  `HR[6]` register'ı eklenmiştir (aşağıya bakın).

## 2. Holding Register Haritası

Sunucu `127.0.0.1:5020`, cihaz (unit) kimliği `1`. Adresler 0 tabanlıdır.

| Register | Ad | Yazan | Değerler |
|---|---|---|---|
| `HR[0]` | Görev Komutu / Tetikleyici | PLC | `0`: Görev Yok, `1`: Yeni Görev Atandı |
| `HR[1]` | Alma Noktası | PLC | `1`: P1, `2`: P2, `3`: P3 |
| `HR[2]` | Bırakma Noktası | PLC | `1`: D1, `2`: D2, `3`: D3 |
| `HR[3]` | AGV Durumu / İstek | AGV | `0`: Beklemede, `1`: Alma Noktasına Gidiyor, `2`: Yük Alınıyor, `3`: Otomatik Kapıda – İzin Bekliyor, `4`: Bırakma Noktasına Gidiyor, `5`: Yük Bırakılıyor, `6`: Görev Tamamlandı, `99`: Hata / Zaman Aşımı |
| `HR[4]` | Kapı İzni | PLC | `0`: Kapalı / Beklemede, `1`: Açık / İzin Verildi |
| `HR[5]` | Arıza Simülasyonu Bayrağı | AGV arayüzü (test amaçlı) | `0`: Normal Mod, `1`: İletişim Kopukluğu / Yanıtsızlık Simülasyonu |
| `HR[6]` | Kapı İstek No *(ek register)* | AGV | `0`: İstek yok, `1–3`: Kapı izni deneme numarası |
| `HR[7]` | AGV Heartbeat *(ek register)* | AGV | 1–65535 arası, her saniye 1 artan sayaç |
| `HR[8]` | PLC Heartbeat *(ek register)* | PLC | 1–65535 arası, her saniye 1 artan sayaç |

**Not (`HR[6]`):** `HR[3]=3` değeri yeniden denemede aynı kaldığı için PLC "yeni bir istek geldi" bilgisini bundan ayıramaz.
AGV her istekte deneme numarasını `HR[6]`'ya yazar; PLC bu değer değişince yeni istek olarak işler.
Böylece "3 denemeli yeniden deneme" PLC tarafında da görünür hâle gelir.

**Not (`HR[7]`, `HR[8]`):** Karşı tarafın yaşayıp yaşamadığını anlamak içindir (bkz. [Heartbeat / Watchdog](#heartbeat--watchdog)).

**Not (Kapıya yaklaşma):** `Otomatik Kapıya Yaklaşıyor` AGV'nin yerel bir fazıdır (arayüzde görünür); haritada ayrı bir
kodu olmadığı için PLC'ye ayrıca yazılmaz, `HR[3]` bu sırada `2` kalır ve kapıya varınca `3` olur.

## 3. Kurulum ve Çalıştırma

Gereksinimler: Python 3.10 veya üzeri, Tkinter (Windows/macOS Python kurulumunda hazırdır;
Debian/Ubuntu için `sudo apt install python3-tk`). Test edilen sürüm: `pymodbus 3.16.3`.

```bash
# 1) Bağımlılıkları kur (isteğe bağlı: önce sanal ortam)
python -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -r requirements.txt

# 2) Önce fabrika PLC'sini başlat (1. terminal)
python factory_plc.py

# 3) Sonra AGV ve arayüzü başlat (2. terminal)
python agv_robot.py
```

AGV, PLC henüz çalışmıyorsa 2 saniyede bir yeniden bağlanmayı dener; arayüzde "Bağlantı Yok" görünür.
PLC'yi `Ctrl+C` ile durdurabilirsin.

### Komut satırı seçenekleri

Tüm seçenekler isteğe bağlıdır; hiçbiri verilmezse ödevdeki varsayılan değerler kullanılır.
`python factory_plc.py --help` ve `python agv_robot.py --help` ile de görebilirsin.

**`factory_plc.py`**

| Seçenek | Varsayılan | Açıklama |
|---|---|---|
| `--host`, `--port` | `127.0.0.1`, `5020` | Dinlenecek adres ve port |
| `--door-min`, `--door-max` | `3`, `8` | Kapı izni için bekleme aralığı (sn) |
| `--drop-prob` | `0.20` | Rastgele yanıtsızlık olasılığı (0–1) |
| `--task-delay` | `2` | Boşta kalınca yeni görev atama gecikmesi (sn) |
| `--heartbeat-timeout` | `5` | AGV heartbeat watchdog süresi (sn) |
| `--freeze-after` | – | **Test:** N sn sonra PLC programını dondurur (sunucu açık kalır) |
| `--seed` | – | Rastgelelik tohumu (tekrarlanabilir demo) |
| `--fast` | – | Hızlı demo: kapı 1–2,5 sn, görev gecikmesi 0,5 sn |

**`agv_robot.py`**

| Seçenek | Varsayılan | Açıklama |
|---|---|---|
| `--host`, `--port` | `127.0.0.1`, `5020` | Bağlanılacak PLC |
| `--phase-min`, `--phase-max` | `2`, `3` | Hareket/yükleme fazı süresi aralığı (sn) |
| `--door-timeout` | `10` | Kapı izni bekleme süresi (sn) |
| `--max-attempts` | `3` | Kapı izni deneme sayısı |
| `--heartbeat-timeout` | `5` | PLC heartbeat watchdog süresi (sn) |
| `--log-dir`, `--no-csv` | `./logs` | CSV kayıt klasörü / kaydı kapatma |
| `--fast` | – | Hızlı demo: fazlar 0,5–1 sn, kapı zaman aşımı 4 sn |

Örnekler:

```bash
# Hızlı geliştirme/deneme (iki programda da --fast)
python factory_plc.py --fast
python agv_robot.py --fast

# Hata senaryosunu her seferinde göster: PLC kapı isteklerine hiç yanıt vermesin
python factory_plc.py --drop-prob 1.0

# Başka bir portta çalıştır
python factory_plc.py --port 5021
python agv_robot.py --port 5021
```

### Arayüz

- **Bağlantı Durumu:** Bağlı / Bağlantı Yok, PLC heartbeat durumu ve arıza simülasyonunun açık olup olmadığı.
- **Anlık AGV Durumu:** Renkli rozet. Yeşil: aktif/tamamlandı, Sarı: kapıda bekliyor/yeniden deniyor, Kırmızı: hata, Gri: beklemede/bağlantı yok.
- **Aktif Görev Bilgisi:** `Alış: P2 -> Bırakış: D1` ve `Kapı İzni Denemesi: 1/3` (kalan süre ile).
- **Saha Haritası:** Alma (P1–P3) ve bırakma (D1–D3) noktaları, otomatik kapı ve AGV canlı görünür. Aktif görevin noktaları mavi çerçeveyle
  vurgulanır; kapı izin gelince açılır; AGV rengi durum rozetiyle aynıdır.
- **Görev İstatistikleri:** Tamamlanan/hatalı görev sayısı, kapı zaman aşımı sayısı, ortalama ve son görev süresi.
- **Mesaj Geçmişi:** `[SS:DD:ss.mmm]` zaman damgalı kayıtlar. Her register **yazması** ve her register değerinin **değişimi** (okuma) ile durum geçişleri,
  yeniden denemeler ve hatalar listelenir. Aynı değerin her 0,5 sn'de tekrar okunması ve heartbeat trafiği kaydı şişirmemesi için yazılmaz.
- **AGV Sıfırla:** Yalnızca hata durumunda aktiftir; arıza bayrağını ve AGV durumunu sıfırlar, yeni bir döngü başlatır.
- **Kapı Zaman Aşımı Simüle Et:** PLC'de `HR[5] = 1` yazar. PLC kapı isteklerini yanıtsız bırakır.

### 2 dakikalık demo için önerilen akış

1. Her iki programı başlat; bir görevin P→D akışını uçtan uca göster (yaklaşık 25–30 sn).
2. Yeni görev atandıktan sonra **Kapı Zaman Aşımı Simüle Et**'e bas.
3. AGV kapıda 10'ar saniyelik 3 deneme yapar (toplam 30 sn) ve `HATA / İLETİŞİM ZAMAN AŞIMI` durumuna geçer.
4. **AGV Sıfırla**'ya bas; AGV yeni görevle normal çalışmaya döner.

İpucu: Videoya sığdırmak için `--phase-min 1 --phase-max 1.5 --door-timeout 6` gibi süreleri kısaltabilirsin; mantık aynı kalır.

## 4. Haberleşme Mesajları Tablosu

Modbus'ta tüm işlemler AGV'nin (istemci) PLC'yi okuması/yazmasıyla gerçekleşir. "Gönderen" sütunu, değeri **üreten / register'a yazan** tarafı belirtir;
PLC'nin yazdığı değerleri AGV periyodik okuyarak alır. Kapı izni gibi kritik bilgilerde AGV 0,25 sn aralıkla okur.

| Mesaj / Register Adı | Gönderen (PLC / AGV) | İçerik ve Değerler | Ne Zaman Gönderilir |
|---|---|---|---|
| Yeni Görev (`HR[0]`, `HR[1]`, `HR[2]`) | PLC | `HR[1]`=alma noktası (1–3 → P1–P3), `HR[2]`=bırakma noktası (1–3 → D1–D3), ardından `HR[0]=1` | AGV beklemedeyken (`HR[3]=0`) ve aktif görev yokken, yaklaşık 2 sn sonra rastgele seçilir |
| Alma Noktasına Gidiyor (`HR[3]=1`) | AGV | Durum kodu `1` | AGV görevi okuduğunda |
| Yük Alınıyor (`HR[3]=2`) | AGV | Durum kodu `2` | Alma noktasına varıldıktan sonra (2–3 sn hareket sonrası) |
| Kapıda İzin Bekliyor (`HR[3]=3`) | AGV | Durum kodu `3` | Otomatik kapıya varıldığında |
| Kapı İzin İsteği (`HR[6]`) | AGV | Deneme numarası `1`, `2` veya `3` | Kapıya varınca (deneme 1); 10 sn içinde izin gelmezse her yeniden denemede (deneme 2 ve 3) |
| Kapı İzni Verildi (`HR[4]=1`) | PLC | `1` = açık / izin verildi | İstekten 3–8 sn sonra rastgele. Rastgele (%20) veya `HR[5]=1` ise **verilmez** (yanıtsızlık). AGV heartbeat'i kayıpsa da verilmez |
| Kapı İzni Kapat (`HR[4]=0`) | PLC | `0` = kapalı | AGV `HR[3]=3` durumundan çıkınca (kapıdan geçince) veya görev sıfırlanınca |
| Bırakma Noktasına Gidiyor (`HR[3]=4`) | AGV | Durum kodu `4` | Kapı izni (`HR[4]=1`) okunduktan hemen sonra |
| Yük Bırakılıyor (`HR[3]=5`) | AGV | Durum kodu `5` | Bırakma noktasına varıldıktan sonra |
| Görev Tamamlandı (`HR[3]=6`) | AGV | Durum kodu `6` | Yük bırakma bittiğinde, fabrikaya bildirim |
| Görev Sıfırlama (`HR[0]`, `HR[1]`, `HR[2]`, `HR[4]`, `HR[6]` = 0) | PLC | Tüm görev ve kapı registerları `0` | PLC `HR[3]=6` gördüğünde (veya hatadan sonra AGV sıfırlanınca). AGV bunu görünce `HR[3]=0` yazar |
| Hata / Zaman Aşımı (`HR[3]=99`) | AGV | Durum kodu `99` | 3 denemede de (3 × 10 sn) kapı izni gelmezse |
| Arıza Simülasyonu (`HR[5]`) | AGV arayüzü | `1` = yanıtsızlık simülasyonu, `0` = normal | "Kapı Zaman Aşımı Simüle Et" butonunda `1`; "AGV Sıfırla"da `0` |
| AGV Sıfırlama (`HR[3]=0`) | AGV | Durum kodu `0` | Hata sonrası "AGV Sıfırla" butonunda; görev sonrası da döngü bitince |
| AGV Heartbeat (`HR[7]`) | AGV | 1–65535 arası artan sayaç | Her 1 sn |
| PLC Heartbeat (`HR[8]`) | PLC | 1–65535 arası artan sayaç | Her 1 sn (AGV her 1 sn'de okur) |

### Kullanılan Modbus fonksiyon kodları

| İşlem | Fonksiyon kodu | `pymodbus` çağrısı |
|---|---|---|
| Register okuma (tek veya blok, ör. `HR[0]`–`HR[6]`) | **FC03** – Read Holding Registers | `read_holding_registers(adres, count=n)` |
| Tek register yazma (durum, istek no, heartbeat, arıza bayrağı) | **FC06** – Write Single Register | `write_register(adres, değer)` |

Tüm değerler 16 bitlik işaretsiz tamsayıdır. Görev bilgisi (`HR[0]`–`HR[2]`) tek blok okumayla alınır; her yazma ayrı bir FC06 isteğidir.
Bu yüzden PLC görevi atarken önce `HR[1]` ve `HR[2]`'yi, **en son** `HR[0]=1`'i yazar: AGV tetikleyiciyi gördüğünde nokta bilgileri hazır olur.

## 5. Mesaj Akış Şemaları

Modbus'ta ok yönü her zaman AGV'den PLC'ye (istek) başlar; PLC'nin kendi register bankasına yazması notlarla gösterilmiştir.

### 5.1 Normal akış (kapı izni ilk denemede geliyor)

```mermaid
sequenceDiagram
    participant PLC as Fabrika PLC (sunucu)
    participant AGV as AGV (istemci)
    Note over PLC: Boşta, 2 sn sonra rastgele görev seçer
    Note over PLC: HR1=P, HR2=D yazılır, en son HR0=1
    AGV->>PLC: HR0-HR6 oku (her 0,5 sn)
    PLC-->>AGV: HR0=1, HR1=2, HR2=1 (Alış P2, Bırakış D1)
    AGV->>PLC: HR3 = 1 (Alma Noktasına Gidiyor)
    AGV->>PLC: HR3 = 2 (Yük Alınıyor)
    Note over AGV: Kapıya yaklaşır (yerel faz)
    AGV->>PLC: HR3 = 3 (Kapıda izin bekliyor)
    AGV->>PLC: HR6 = 1 (izin isteği, deneme 1)
    Note over PLC: 3-8 sn rastgele bekler
    Note over PLC: HR4 = 1 yazılır (izin)
    AGV->>PLC: HR4 oku (her 0,25 sn)
    PLC-->>AGV: HR4 = 1
    AGV->>PLC: HR3 = 4 (Bırakma Noktasına Gidiyor)
    Note over PLC: Kapı kapanır, HR4 = 0
    AGV->>PLC: HR3 = 5 (Yük Bırakılıyor)
    AGV->>PLC: HR3 = 6 (Görev Tamamlandı)
    Note over PLC: HR0, HR1, HR2, HR4, HR6 = 0
    AGV->>PLC: HR0 oku
    PLC-->>AGV: HR0 = 0 (PLC onayladı)
    AGV->>PLC: HR3 = 0 (Beklemede)
```

### 5.2 Hata senaryosu (3 denemede de yanıt yok)

```mermaid
sequenceDiagram
    participant PLC as Fabrika PLC (sunucu)
    participant AGV as AGV (istemci)
    AGV->>PLC: HR3 = 3 (Kapıda izin bekliyor)
    AGV->>PLC: HR6 = 1 (deneme 1)
    Note over PLC: HR5=1 veya rastgele kopukluk, yanıt yok
    Note over AGV: 10 sn bekler, HR4 hep 0, zaman aşımı
    AGV->>PLC: HR6 = 2 (deneme 2)
    Note over AGV: 10 sn bekler, zaman aşımı
    AGV->>PLC: HR6 = 3 (deneme 3)
    Note over AGV: 10 sn bekler, zaman aşımı
    AGV->>PLC: HR3 = 99 (HATA / İletişim zaman aşımı)
    Note over AGV: Güvenli şekilde durur
    Note over AGV: Operatör AGV Sıfırla der
    AGV->>PLC: HR5 = 0
    AGV->>PLC: HR3 = 0
    Note over PLC: 99 → 0 geçişini görür, görevi iptal eder
    Note over PLC: HR0, HR1, HR2, HR4, HR6 = 0
    Note over PLC: Yeni görev atar
```

### 5.3 Heartbeat / watchdog

```mermaid
sequenceDiagram
    participant PLC as Fabrika PLC (sunucu)
    participant AGV as AGV (istemci)
    loop Her 1 sn
        AGV->>PLC: HR7 = sayaç (AGV heartbeat)
        AGV->>PLC: HR8 oku (PLC heartbeat)
        PLC-->>AGV: HR8 = sayaç
    end
    Note over PLC: HR7 5 sn değişmezse AGV kayıp, kapı izni verilmez
    Note over AGV: HR8 5 sn değişmezse PLC programı kayıp, arayüzde uyarı
```

## 6. Ek Özellikler

### Heartbeat / Watchdog

TCP bağlantısının açık olması, karşıdaki programın çalıştığını garanti etmez (PLC programı kilitlenmiş ama Modbus sunucusu açık kalabilir).
Bu yüzden iki taraf da saniyede bir artan bir sayaç yazar:

- **PLC → AGV izlemesi:** AGV, `HR[8]`'i okur. Sayaç 5 sn değişmezse arayüzde `PLC heartbeat: KAYIP` görünür ve mesaj geçmişine `WATCHDOG` uyarısı yazılır.
- **AGV → PLC izlemesi:** PLC, `HR[7]`'yi izler. Sayaç 5 sn değişmezse AGV kayıp sayılır ve **güvenlik için kapı izni verilmez**.
  Heartbeat geri gelince normal çalışma sürer.
- Denemek için: `python factory_plc.py --freeze-after 10` (10 sn sonra PLC programı donar, sunucu açık kalır) ve AGV'yi normal başlat.

### CSV kayıt ve istatistik

`agv_robot.py` her çalıştırmada `logs/` klasörüne iki dosya yazar (Excel'de Türkçe karakterlerle açılır):

- `mesaj_gecmisi_<tarih>.csv`: Arayüzdeki tüm mesaj geçmişi (`zaman_damgasi, seviye, mesaj`).
- `gorev_ozeti_<tarih>.csv`: Görev başına bir satır (`baslangic, bitis, alis_noktasi, birakis_noktasi, sure_sn, kapi_denemesi, sonuc`).

Arayüzdeki istatistik paneli aynı verilerden hesaplanır. Kaydı kapatmak için `--no-csv`.
Gerçek bir çalıştırmanın görev özeti için [`docs/ornek_gorev_ozeti.csv`](docs/ornek_gorev_ozeti.csv) dosyasına bak (13 görev: 12'si tamamlandı, 1'i kapı zaman aşımıyla bitti; 2 görev kapı iznini 2. denemede aldı).

### Saha haritası

Harita yalnızca görselleştirmedir; AGV'nin konumu durum makinesinden gelen hedef noktadan hesaplanır. Alma bölgesi duvarın solunda,
bırakma bölgesi sağındadır; AGV duvarı yalnızca otomatik kapıdan geçer. Kapı, izin verildiğinde veya AGV kapı bölgesindeyken açık görünür.

## 7. Testler

```bash
pip install -r requirements-dev.txt
pytest
```

19 test iki gruba ayrılır (yaklaşık 25 sn):

- **PLC mantığı (birim testleri, `tests/test_plc_logic.py`):** Ağ kullanmadan, sahte saatle çalışır. Görev atama, kapı izninin 3–8 sn aralığında gelmesi,
  `HR[5]=1` ve rastgele yanıtsızlığın izni engellemesi, aynı istek numarasının iki kez işlenmemesi, görev/hata sonrası sıfırlama ve heartbeat watchdog'unu doğrular.
- **Uçtan uca (`tests/test_agv_integration.py`):** Gerçek `factory_plc.py` sürecini boş bir portta başlatıp AGV'yi bağlar. Tam görev döngüsünü ve CSV çıktısını,
  3 denemeli hata + sıfırlamayı, arıza butonu bayrağını, donmuş PLC'nin watchdog ile algılanmasını ve PLC yeniden başlatılınca AGV'nin yeniden bağlanıp görevi tamamlamasını doğrular.

## 8. Tasarım Kararları

- **PLC mantığı saf fonksiyon gibi tasarlandı:** `PlcLogic.step(registerlar, zaman)` yalnızca yazılacak register listesini döndürür; Modbus erişimi ayrı bir iş parçacığındadır.
  Bu sayede mantık, ağ ve gerçek zaman beklemeden test edilebilir.
- **Register bankası `SimDevice` / `SimData` ile tanımlı:** `pymodbus 3.16`'da eski `ModbusSequentialDataBlock` / `ModbusSlaveContext`
  sınıfları kullanımdan kaldırıldı (v4'te silinecek) ve sunucu verisini kopyalıyor; yeni API ile deprecation uyarısı alınmaz.
  PLC tarama programı bankaya sunucunun kendi portu üzerinden (loopback istemci) erişir.
- **Yeniden deneme mantığı:** AGV her kapı isteğinde en fazla 10 sn bekler (0,25 sn'de bir `HR[4]` okur), toplam 3 deneme yapar,
  sonra `HR[3]=99` yazıp güvenli biçimde durur. Sıfırlama komutu gelene kadar yeni görev almaz.
- **Bağlantı kopması:** Modbus çağrısı başarısız olursa AGV bağlantıyı "Yok" gösterir ve 2 saniyede bir yeniden bağlanmayı dener;
  bağlantı gelince kaldığı yerden devam eder. Hata mesajı her denemede değil, yalnızca bağlantı koptuğunda yazılır.
- **İş parçacığı güvenliği:** Tek Modbus istemcisi bir kilitle korunur; arayüzün butonları (ör. arıza simülasyonu) ayrı bir
  iş parçacığında çalışır, böylece arayüz hiçbir zaman ağ çağrısı beklemez.
- **Ödevdeki haritaya ekler:** `HR[6]` (deneme numarası), `HR[7]` ve `HR[8]` (heartbeat). Ödevin istediği `HR[0]`–`HR[5]` aynen korunmuştur.

## 9. Bilinen Sınırlar ve Geliştirme Fikirleri

Bu proje bir **simülasyondur**; aşağıdaki sınırları bilerek tasarlandı veya kapsam dışı bırakıldı.

**Sınırlar**

- **Polling:** Modbus'ta sunucu istemciye kendiliğinden mesaj gönderemez. AGV bu yüzden PLC'yi periyodik okur (boşta 0,5 sn, kapıda 0,25 sn); tepki süresi bu aralıkla sınırlıdır.
- **Yalnızca localhost:** Gerçek kablosuz ağdaki gecikme, paket kaybı ve kopmalar denenmedi. AGV, bağlantı koparsa 2 sn aralıkla yeniden bağlanır
  (boştayken PLC yeniden başlatma senaryosu testle doğrulandı); görev sırasında PLC yeniden başlarsa görevin kurtarılması garanti edilmedi ve test edilmedi.
- **Güvenlik yok:** Modbus TCP'de kimlik doğrulama ve şifreleme yoktur. Gerçek bir tesiste ağ ayrımı (VLAN), güvenlik duvarı veya VPN gerekir.
- **Güvenlik fonksiyonları yok:** Acil stop, çarpışma önleme veya güvenlik PLC'si simüle edilmedi. Watchdog, bunların yerine geçmez; yalnızca iletişim sağlığını izler.
- **Tek AGV, tek kapı:** Cihaz kimliği (unit id) `1` kullanılır. Birden fazla AGV için ayrı register blokları veya cihaz kimlikleri ile bir görev kuyruğu gerekir.
- **Görev seçimi rastgele:** PLC gerçek bir planlama veya öncelik mantığı çalıştırmaz.
- **Arayüz otomatik test edilmiyor:** PLC mantığı ve AGV durum makinesi testlerle doğrulanır; Tkinter penceresi elle denenir.
- **Sabit watchdog süreleri:** Heartbeat zaman aşımı (5 sn) ölçüme dayanmaz, makul bir varsayımdır; `--heartbeat-timeout` ile değiştirilebilir.

**Geliştirme fikirleri**

- Gerçek bir PLC yazılımıyla (ör. OpenPLC) aynı register haritasını denemek.
- Ağ gecikmesi ve paket kaybı simülasyonu (ör. bir TCP vekil sunucusu veya `tc netem`) ile yeniden deneme sürelerini ölçüp ayarlamak.
- Görev kuyruğu ve birden fazla AGV desteği.
- CSV kayıtlarından görev süresi dağılımı ve hata oranı analizi.

## 10. Dosya Yapısı

```
├── factory_plc.py          # Fabrika PLC'si (Modbus TCP sunucu + PlcLogic)
├── agv_robot.py            # AGV durum makinesi + Tkinter arayüzü (Modbus TCP istemci)
├── requirements.txt        # Çalıştırma bağımlılığı (pymodbus)
├── requirements-dev.txt    # Test bağımlılıkları (pytest)
├── pytest.ini
├── docs/                   # README ekran görüntüleri
├── tests/
│   ├── conftest.py
│   ├── test_plc_logic.py
│   └── test_agv_integration.py
└── logs/                   # Çalışırken oluşur (CSV kayıtları)
```
