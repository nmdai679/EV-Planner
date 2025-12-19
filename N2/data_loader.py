import json
import uuid
from models import ChargingStation, TramThuPhi, DuongCaoToc
from utils import select_file

def load_data():
    print("📂 --- BẮT ĐẦU TẢI DỮ LIỆU ---")
    stations, tolls, highways = [], [], []
    f_json = select_file("Chọn file JSON Trạm Sạc", [("JSON files","*.json")])
    if f_json:
        with open(f_json,'r',encoding='utf-8') as f:
            for item in json.load(f):
                stations.append(ChargingStation(
                    id=item['id'],
                    name=item['name'],
                    lat=float(item['lat']),
                    lon=float(item['lon']),
                    type=item.get('type','AC'),
                    power_kw=float(item.get('power_kw',60))
                ))
    print(f"✅ {len(stations)} trạm sạc.")
    f_toll = select_file("Chọn file JSON Trạm Thu Phí", [("JSON files","*.json")])
    if f_toll:
        with open(f_toll,'r',encoding='utf-8') as f:
            for item in json.load(f):
                c = item.get('coordinates', {})
                tolls.append(TramThuPhi(
                    id=item.get('id', str(uuid.uuid4())),
                    name=item.get('name','Trạm thu phí'),
                    lat=float(c.get('latitude',0)),
                    lon=float(c.get('longitude',0)),
                    charge=float(item.get('charge',20000))
                ))
    print(f"✅ {len(tolls)} trạm thu phí.")
    f_hw = select_file("Chọn file JSON Cao Tốc", [("JSON files","*.json")])
    if f_hw:
        with open(f_hw,'r',encoding='utf-8') as f:
            for item in json.load(f):
                path = [(float(c[1]), float(c[0])) for c in item.get('vi_tri',[]) if len(c)>=2]
                if path:
                    highways.append(DuongCaoToc(item.get('id',str(uuid.uuid4())), item.get('ten_cao_toc',''), path))
    print(f"✅ {len(highways)} cao tốc.")
    return stations, tolls, highways