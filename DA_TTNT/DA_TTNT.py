"""
EV Smart Planner - FIXED VERSION
- Sử dụng OSRM routing thực tế thay vì đường chim bay
- Tránh cao tốc/thu phí bằng exclude parameters
- Tối ưu A* algorithm
"""

from flask import Flask, render_template_string, request, jsonify
from tkinter import Tk, filedialog
from dataclasses import dataclass, field
from typing import List, Tuple, Optional
import math, requests, json, uuid
from heapq import heappush, heappop
import folium
from folium.plugins import MarkerCluster
import polyline

# ==================== DATA STRUCTURES ====================

@dataclass
class ChargingStation:
    id: str
    name: str
    lat: float
    lon: float
    type: str
    power_kw: float

@dataclass
class TramThuPhi:
    id: str
    name: str
    lat: float
    lon: float
    charge: float

@dataclass
class DuongCaoToc:
    id: str
    name: str
    coordinates: List[Tuple[float, float]]

@dataclass
class EVConfig:
    battery_capacity_kwh: float
    current_battery_percent: float
    full_range_km: float
    consumption_kwh_per_100km: float
    safe_battery_threshold: float

@dataclass(order=True)
class AStarNode:
    f_cost: float
    g_cost: float = field(compare=False)
    h_cost: float = field(compare=False)
    position: Tuple[float, float] = field(compare=False)
    battery_percent: float = field(compare=False)
    charging_stops: Tuple[Tuple[str, float, float], ...] = field(compare=False)
    waypoints: Tuple[Tuple[float, float], ...] = field(compare=False)
    
    def __hash__(self):
        return hash((round(self.position[0],4), round(self.position[1],4), round(self.battery_percent,1)))

# ==================== UTILS ====================

def select_file(title, filetypes):
    root = Tk()
    root.withdraw()
    root.attributes('-topmost', True)
    file_path = filedialog.askopenfilename(title=title, filetypes=filetypes)
    root.destroy()
    return file_path

def haversine(p1, p2):
    R = 6371
    dlat = math.radians(p2[0]-p1[0])
    dlon = math.radians(p2[1]-p1[1])
    a = math.sin(dlat/2)**2 + math.cos(math.radians(p1[0]))*math.cos(math.radians(p2[0]))*math.sin(dlon/2)**2
    return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))

def simplify_coords(coords, epsilon=0.0005):
    """Douglas-Peucker - giảm số điểm nhưng giữ hình dạng"""
    if len(coords) < 3: return coords
    
    def perpendicular_distance(point, line_start, line_end):
        x0, y0 = point[1], point[0]
        x1, y1 = line_start[1], line_start[0]
        x2, y2 = line_end[1], line_end[0]
        
        num = abs((y2-y1)*x0 - (x2-x1)*y0 + x2*y1 - y2*x1)
        den = math.sqrt((y2-y1)**2 + (x2-x1)**2)
        return num/den if den != 0 else 0
    
    def dp_simplify(points, start, end):
        if end - start <= 1:
            return [points[start], points[end]]
        
        max_dist = 0
        index = start
        
        for i in range(start + 1, end):
            dist = perpendicular_distance(points[i], points[start], points[end])
            if dist > max_dist:
                max_dist = dist
                index = i
        
        if max_dist > epsilon:
            left = dp_simplify(points, start, index)
            right = dp_simplify(points, index, end)
            return left[:-1] + right
        else:
            return [points[start], points[end]]
    
    return dp_simplify(coords, 0, len(coords)-1)

# ==================== LOAD DATA ====================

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

# ==================== ROUTE PLANNER ====================

class EVRoutePlanner:
    def __init__(self):
        self.stations, self.tolls, self.highways = load_data()
        self.cache_geo = {}
        self.cache_routes = {}

    def dist(self, p1, p2): 
        return haversine(p1, p2)

    def geocode(self, query):
        if query in self.cache_geo: 
            return self.cache_geo[query]
        try:
            r = requests.get(
                f"https://nominatim.openstreetmap.org/search?q={query}&countrycodes=vn&format=json&limit=1",
                headers={'User-Agent':'EVApp'}, timeout=5
            ).json()
            if r:
                res = (float(r[0]['lat']), float(r[0]['lon']))
                self.cache_geo[query] = res
                return res
        except: 
            pass
        return None

    def route_passes_through_tolls(self, coords):
        """Kiểm tra route có đi qua trạm thu phí không"""
        if not coords or len(coords) < 2:
            return []
        
        # Sample route để tăng tốc (check mỗi 50m)
        sampled = coords[::max(1, len(coords)//200)]
        
        tolls_hit = []
        for toll in self.tolls:
            toll_pos = (toll.lat, toll.lon)
            # Kiểm tra có điểm nào trong route gần trạm thu phí < 100m
            if any(self.dist(toll_pos, point) < 0.1 for point in sampled):
                tolls_hit.append(toll)
        
        return tolls_hit
    
    def get_route_osrm(self, start, end, avoid_highways=False, avoid_tolls=False, retries=3):
        """Lấy route từ OSRM với POST-CHECK tránh toll"""
        key = (round(start[0],4), round(start[1],4), round(end[0],4), round(end[1],4), avoid_highways, avoid_tolls)
        if key in self.cache_routes: 
            return self.cache_routes[key]

        # OSRM base URL
        url = f"http://router.project-osrm.org/route/v1/driving/{start[1]},{start[0]};{end[1]},{end[0]}"
        params = "?overview=full&geometries=polyline&steps=false"
        
        # Thêm exclude motorway nếu cần
        if avoid_highways:
            params += "&exclude=motorway"
        
        full_url = url + params
        print(f"  🌐 OSRM URL: {full_url}")
        
        best_route = None
        
        for attempt in range(retries):
            try:
                r = requests.get(full_url, timeout=15)
                print(f"    Attempt {attempt+1}: Status {r.status_code}")
                
                if r.status_code == 200:
                    data = r.json()
                    
                    if data.get('code') == 'Ok' and data.get('routes'):
                        route = data['routes'][0]
                        geometry = route.get('geometry', '')
                        
                        if not geometry:
                            print(f"    ⚠️ Empty geometry!")
                            continue
                        
                        coords = polyline.decode(geometry)
                        print(f"    ✅ Decoded {len(coords)} coordinates")
                        
                        if len(coords) < 2:
                            print(f"    ⚠️ Too few coordinates!")
                            continue
                        
                        result = {
                            'distance': route['distance'] / 1000,
                            'duration': route['duration'] / 3600,
                            'coords': coords
                        }
                        
                        # POST-CHECK: Kiểm tra có đi qua toll không
                        if avoid_tolls:
                            tolls_on_route = self.route_passes_through_tolls(coords)
                            if tolls_on_route:
                                print(f"    ⛔ Route đi qua {len(tolls_on_route)} trạm thu phí!")
                                # Apply HEAVY PENALTY thay vì reject hoàn toàn
                                result['distance'] *= 2.5  # Penalty x2.5
                                result['duration'] *= 2.0  # Penalty x2
                                result['has_tolls'] = True
                                result['toll_count'] = len(tolls_on_route)
                            else:
                                print(f"    ✅ Route không đi qua trạm thu phí")
                                result['has_tolls'] = False
                                result['toll_count'] = 0
                        else:
                            result['has_tolls'] = False
                            result['toll_count'] = 0
                        
                        if best_route is None or result['distance'] < best_route['distance']:
                            best_route = result
                        
                        # Nếu tìm được route không có toll, dùng luôn
                        if avoid_tolls and not result.get('has_tolls'):
                            break
                            
            except Exception as e:
                print(f"    ❌ Exception: {e}")
                continue
        
        if best_route:
            self.cache_routes[key] = best_route
            return best_route
        
        # Fallback: đường thẳng
        print(f"  ⚠️ Using fallback straight line")
        d = self.dist(start, end) * 1.4
        return {
            'distance': d,
            'duration': d / 50,
            'coords': [start, end],
            'has_tolls': False,
            'toll_count': 0
        }

    def is_near_toll(self, station_pos):
        """Kiểm tra trạm sạc có gần trạm thu phí không"""
        for toll in self.tolls:
            if self.dist(station_pos, (toll.lat, toll.lon)) < 1.0:  # Tăng lên 1km
                return True
        return False

    def is_on_highway(self, station_pos):
        """Kiểm tra trạm sạc có nằm trên cao tốc không"""
        for hw in self.highways:
            if any(self.dist(station_pos, hw_point) < 1.0 for hw_point in hw.coordinates):  # Tăng lên 1km
                return True
        return False

    def find_reachable_stations(self, pos, end, curr_battery_pct, cfg, opts):
        """Tìm trạm sạc khả thi dùng OSRM THỰC TẾ"""
        candidates = []
        kwh_per_km = cfg.battery_capacity_kwh / cfg.full_range_km
        
        for station in self.stations:
            station_pos = (station.lat, station.lon)
            
            # Filter tránh cao tốc/thu phí CẢ TRẠM SẠC
            if opts['avoid_tolls'] and self.is_near_toll(station_pos):
                continue
            if opts['avoid_highways'] and self.is_on_highway(station_pos):
                continue
            
            # Lấy khoảng cách OSRM THỰC TẾ - TRUYỀN avoid_tolls
            route_to_station = self.get_route_osrm(pos, station_pos, opts['avoid_highways'], opts['avoid_tolls'])
            dist_km = route_to_station['distance']
            
            # Kiểm tra đủ pin đến trạm
            battery_needed = (dist_km * kwh_per_km / cfg.battery_capacity_kwh) * 100
            if curr_battery_pct - battery_needed < cfg.safe_battery_threshold:
                continue
            
            # Tính heuristic đến đích - TRUYỀN avoid_tolls
            route_to_end = self.get_route_osrm(station_pos, end, opts['avoid_highways'], opts['avoid_tolls'])
            dist_to_end = route_to_end['distance']
            
            candidates.append({
                'station': station,
                'distance': dist_km,
                'heuristic': dist_to_end,
                'battery_cost': battery_needed
            })
        
        # Sort theo khoảng cách thực tế
        return sorted(candidates, key=lambda x: x['distance'])[:10]

    def solve_astar(self, start, end, cfg: EVConfig, opts):
        """A* với OSRM routing thực tế"""
        open_set = []
        heappush(open_set, AStarNode(
            f_cost=0,
            g_cost=0,
            h_cost=0,
            position=start,
            battery_percent=cfg.current_battery_percent,
            charging_stops=(),
            waypoints=(start,)
        ))
        
        visited = set()
        kwh_per_km = cfg.battery_capacity_kwh / cfg.full_range_km
        
        while open_set:
            current = heappop(open_set)
            
            state = (round(current.position[0],4), round(current.position[1],4), round(current.battery_percent,1))
            if state in visited:
                continue
            visited.add(state)
            
            # Kiểm tra đến đích - TRUYỀN avoid_tolls
            route_to_goal = self.get_route_osrm(current.position, end, opts['avoid_highways'], opts['avoid_tolls'])
            dist_to_goal = route_to_goal['distance']
            battery_needed = (dist_to_goal * kwh_per_km / cfg.battery_capacity_kwh) * 100
            
            if current.battery_percent - battery_needed >= cfg.safe_battery_threshold:
                return self.build_final_path(current, end, cfg, opts)
            
            # Tìm trạm sạc tiếp theo
            reachable = self.find_reachable_stations(
                current.position, end, current.battery_percent, cfg, opts
            )
            
            for item in reachable:
                station = item['station']
                dist = item['distance']
                battery_cost = item['battery_cost']
                
                battery_after = current.battery_percent - battery_cost
                target_battery = min(100, battery_after + 40)  # Sạc thêm 40%
                charge_time = ((target_battery - battery_after) / 100 * cfg.battery_capacity_kwh) / station.power_kw
                
                # Tính cost theo priority
                if opts['priority'] == 'time':
                    step_cost = (dist / 60) + charge_time  # hours
                    h = item['heuristic'] / 60
                elif opts['priority'] == 'distance':
                    step_cost = dist
                    h = item['heuristic']
                else:  # charging_stops
                    step_cost = 1 + charge_time
                    h = 0
                
                heappush(open_set, AStarNode(
                    f_cost=current.g_cost + step_cost + h,
                    g_cost=current.g_cost + step_cost,
                    h_cost=h,
                    position=(station.lat, station.lon),
                    battery_percent=target_battery,
                    charging_stops=current.charging_stops + ((station.id, battery_after, target_battery),),
                    waypoints=current.waypoints + ((station.lat, station.lon),)
                ))
        
        return None

    def build_final_path(self, node, end_pos, cfg, opts):
        """Xây dựng đường đi cuối cùng với OSRM polyline"""
        waypoints = list(node.waypoints) + [end_pos]
        all_coords = []
        total_dist = 0
        total_time = 0
        
        print(f"\n🔍 DEBUG: Building path with {len(waypoints)} waypoints")
        
        # Lấy OSRM route cho từng segment - TRUYỀN avoid_tolls
        for i in range(len(waypoints) - 1):
            start_wp = waypoints[i]
            end_wp = waypoints[i+1]
            print(f"  Segment {i+1}: {start_wp} → {end_wp}")
            
            route = self.get_route_osrm(start_wp, end_wp, opts['avoid_highways'], opts['avoid_tolls'])
            if route and route.get('coords'):
                segment_coords = route['coords']
                print(f"    ✅ OSRM returned {len(segment_coords)} points")
                
                # QUAN TRỌNG: Tránh duplicate points khi nối segments
                if all_coords and segment_coords:
                    # Bỏ điểm đầu của segment mới nếu trùng điểm cuối segment cũ
                    if self.dist(all_coords[-1], segment_coords[0]) < 0.001:  # < 1m
                        segment_coords = segment_coords[1:]
                
                all_coords.extend(segment_coords)
                total_dist += route['distance']
                total_time += route['duration']
            else:
                print(f"    ❌ OSRM failed, using fallback")
                # Fallback: thêm điểm thẳng
                if not all_coords or self.dist(all_coords[-1], end_wp) > 0.001:
                    all_coords.append(end_wp)
        
        print(f"  📊 Total coords before simplify: {len(all_coords)}")
        
        # Simplify để giảm số điểm
        if len(all_coords) > 2:
            all_coords = simplify_coords(all_coords, epsilon=0.0003)
            print(f"  📊 Total coords after simplify: {len(all_coords)}")
        
        if len(all_coords) < 2:
            print(f"  ⚠️ WARNING: Too few coords, using waypoints directly")
            all_coords = waypoints
        
        # Tính thông tin sạc
        stops_info = []
        total_charge_time = 0
        for station_id, battery_in, battery_out in node.charging_stops:
            station = next(s for s in self.stations if s.id == station_id)
            charge_time = ((battery_out - battery_in) / 100 * cfg.battery_capacity_kwh) / station.power_kw
            total_charge_time += charge_time
            stops_info.append({
                'station': station,
                'in': battery_in,
                'out': battery_out
            })
        
        # Detect tolls
        path_tolls = []
        toll_cost = 0
        sampled = all_coords[::max(1, len(all_coords)//100)]  # Sample 100 điểm
        for toll in self.tolls:
            if min(self.dist((toll.lat, toll.lon), p) for p in sampled) < 0.05:
                path_tolls.append({
                    'name': toll.name,
                    'charge': toll.charge,
                    'lat': toll.lat,
                    'lon': toll.lon
                })
                toll_cost += toll.charge
        
        return {
            'coords': all_coords,
            'dist': total_dist,
            'time_drive': total_time,
            'time_charge': total_charge_time,
            'total_time': total_time + total_charge_time,
            'stops': stops_info,
            'tolls': path_tolls,
            'toll_cost': toll_cost,
            'final_bat': node.battery_percent
        }

# ==================== FLASK WEB ====================

app = Flask(__name__)
planner = EVRoutePlanner()

HTML = """
<!DOCTYPE html>
<html>
<head>
    <title>EV Smart Planner</title>
    <meta charset="utf-8">
    <link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css" />
    <link rel="stylesheet" href="https://cdnjs.cloudflare.com/ajax/libs/font-awesome/6.0.0/css/all.min.css" />
    <style>
        body { margin:0; display:flex; font-family:'Segoe UI', sans-serif; background:#f0f2f5; height:100vh;}
        .sidebar { width:360px; background:white; padding:20px; box-shadow:2px 0 5px rgba(0,0,0,0.1); display:flex; flex-direction:column; overflow-y:auto; z-index:1000;}
        .map { flex:1; }
        h2 { color:#1a73e8; margin-top:0; display:flex; align-items:center; gap:10px; }
        .group { margin-bottom:15px; }
        label { display:block; font-weight:600; margin-bottom:5px; font-size:13px; color:#444; }
        input[type="text"], input[type="number"], select { width:100%; padding:10px; border:1px solid #ddd; border-radius:6px; box-sizing:border-box; }
        .row { display:flex; gap:10px; }
        .options { background:#f8f9fa; padding:10px; border-radius:6px; border:1px solid #eee; }
        .checkbox-group { display:flex; align-items:center; gap:8px; margin-bottom:5px; font-size:13px; cursor:pointer;}
        button { width:100%; padding:12px; background:#1a73e8; color:white; border:none; border-radius:6px; font-weight:bold; cursor:pointer; margin-top:10px; transition:0.2s; }
        button:hover { background:#1557b0; }
        .results { margin-top:20px; border-top:1px solid #eee; padding-top:15px; display:none; }
        .stat-item { display:flex; justify-content:space-between; margin-bottom:8px; font-size:14px; }
        .legend { margin-top:auto; font-size:12px; color:#666; background:#fff; padding:10px; border-radius:8px; border:1px solid #eee;}
        .legend i { width:20px; text-align:center; }
    </style>
</head>
<body>
    <div class="sidebar">
        <h2><i class="fa fa-route"></i> EV Planner</h2>
        
        <div class="group">
            <label>Điểm khởi hành</label>
            <input type="text" id="start" value="Bến Thành, Hồ Chí Minh">
        </div>
        <div class="group">
            <label>Điểm đến</label>
            <input type="text" id="end" value="Đà Lạt, Lâm Đồng">
        </div>        
        <div class="group">
            <label>Dung lượng Pin (kWh)</label>
            <input type="number" id="capacity" value="87.7">
        </div>
        <div class="group">
            <label>Pin hiện tại (%)</label>
            <input type="number" id="current" value="90">
        </div>
        <div class="group">
            <label>Pin an toàn (%)</label>
            <input type="number" id="safe_battery" value="10">
        </div>
        <div class="group">
            <label>Số km đi được khi đầy pin (Full Range)</label>
            <input type="number" id="full_range" value="450" placeholder="VD: 400">
            <small style="color:#666; font-size:11px;">*Hệ thống sẽ tự tính mức tiêu thụ điện</small>
        </div>

        <div class="group options">
            <label>Tùy chọn lộ trình:</label>
            <label class="checkbox-group">
                <input type="checkbox" id="avoid_tolls"> ⛔ Tránh trạm thu phí
            </label>
            <label class="checkbox-group">
                <input type="checkbox" id="avoid_highways"> 🛣️ Tránh cao tốc
            </label>
            <div style="margin-top:10px;">
                <label>Ưu tiên:</label>
                <select id="priority">
                    <option value="time">⏱️ Thời gian ngắn nhất</option>
                    <option value="distance">📏 Quãng đường ngắn nhất</option>
                    <option value="charging_stops">🔌 Ít lần sạc nhất</option>
                </select>
            </div>
        </div>

        <button onclick="planRoute()">🚀 TÌM LỘ TRÌNH</button>
        <div id="timer" style="margin-top:5px;color:#555;font-size:13px;"></div>

        <div id="results" class="results"></div>

        <div class="legend">
            <div><i class="fa fa-square" style="color:#2ecc71"></i> Đường đi OSRM</div>
            <div><i class="fa fa-square" style="color:purple"></i> Cao tốc</div>
            <div><i class="fa fa-plug" style="color:blue"></i> Trạm sạc</div>
            <div><i class="fa fa-money-bill" style="color:red"></i> Trạm thu phí</div>
        </div>
    </div>
    <div id="map" class="map"></div>

    <script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
    <script>
        var map = L.map('map').setView([14.0583, 108.2772], 6);
        L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png').addTo(map);

        async function planRoute() {
            var btn = document.querySelector('button');
            var timerDiv = document.getElementById('timer');
            btn.innerHTML = '<i class="fa fa-spinner fa-spin"></i> Đang tính toán...';
            btn.disabled = true;

            var seconds = 0;
            timerDiv.innerText = `⏱ Đang tính toán: ${seconds}s`;
            var interval = setInterval(() => {
                seconds++;
                timerDiv.innerText = `⏱ Đang tính toán: ${seconds}s`;
            }, 1000);

            var data = {
                start: document.getElementById('start').value,
                end: document.getElementById('end').value,
                capacity: parseFloat(document.getElementById('capacity').value),
                current: parseFloat(document.getElementById('current').value),
                full_range: parseFloat(document.getElementById('full_range').value),
                safe_battery: parseFloat(document.getElementById('safe_battery').value),
                avoid_tolls: document.getElementById('avoid_tolls').checked,
                avoid_highways: document.getElementById('avoid_highways').checked,
                priority: document.getElementById('priority').value
            };

            try {
                var res = await fetch('/api/plan', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify(data)
                });
                var json = await res.json();
                clearInterval(interval);
                timerDiv.innerText = `✅ Tính toán xong sau ${seconds}s`;

                if(json.success) {
                    var mapDiv = document.getElementById('map');
                    var temp = document.createElement('div');
                    temp.innerHTML = json.map_html;
                    var scripts = temp.getElementsByTagName('script');
                    
                    mapDiv.innerHTML = json.map_html;
                    for(var i=0; i<scripts.length; i++) eval(scripts[i].innerText);

                    var r = json.route;
                    var resDiv = document.getElementById('results');
                    resDiv.style.display = 'block';
                    resDiv.innerHTML = `
                        <h3 style="margin-top:0">🏁 Kết quả</h3>
                        <div class="stat-item"><span>Quãng đường:</span> <b>${r.dist.toFixed(1)} km</b></div>
                        <div class="stat-item"><span>Thời gian lái:</span> <b>${r.time_drive.toFixed(1)} giờ</b></div>
                        <div class="stat-item"><span>Thời gian sạc:</span> <b>${r.time_charge.toFixed(1)} giờ</b></div>
                        <div class="stat-item"><span>Tổng thời gian:</span> <b>${r.total_time.toFixed(1)} giờ</b></div>
                        <div class="stat-item"><span>Số lần sạc:</span> <b>${r.stops.length} lần</b></div>
                        <div class="stat-item"><span>Phí cầu đường:</span> <b style="color:red">${r.toll_cost.toLocaleString()} đ</b></div>
                        <div class="stat-item"><span>Pin tại đích:</span> <b>${r.final_bat.toFixed(1)}%</b></div>
                    `;
                } else {
                    alert(json.error);
                }
            } catch(e) {
                clearInterval(interval);
                timerDiv.innerText = '';
                alert("Lỗi: " + e);
            }
            btn.innerHTML = '🚀 TÌM LỘ TRÌNH';
            btn.disabled = false;
        }
    </script>
</body>
</html>
"""

@app.route('/')
def home():
    return render_template_string(HTML)

@app.route('/api/plan', methods=['POST'])
def plan():
    try:
        d = request.json
        start = planner.geocode(d['start'])
        end = planner.geocode(d['end'])
        if not start or not end: 
            return jsonify({'success': False, 'error': 'Không tìm thấy địa điểm'})

        cfg = EVConfig(
            battery_capacity_kwh=d['capacity'],
            current_battery_percent=d['current'],
            full_range_km=d['full_range'],
            consumption_kwh_per_100km=(d['capacity']/d['full_range'])*100,
            safe_battery_threshold=d.get('safe_battery', 10)
        )
        
        opts = {
            'priority': d['priority'],
            'avoid_tolls': d['avoid_tolls'],
            'avoid_highways': d['avoid_highways']
        }
        
        path = planner.solve_astar(start, end, cfg, opts)
        if not path: 
            return jsonify({'success': False, 'error': 'Không tìm thấy lộ trình khả thi.'})

        # Tạo bản đồ
        m = folium.Map(location=start, zoom_start=7)
        
        # Vẽ cao tốc (nếu không tránh)
        if not opts['avoid_highways']:
            for hw in planner.highways:
                folium.PolyLine(hw.coordinates, color='purple', weight=2, opacity=0.3, dash_array='5,5').add_to(m)

        # Trạm sạc
        station_cluster = MarkerCluster(name="Trạm sạc").add_to(m)
        stop_ids = [s['station'].id for s in path.get('stops', [])]
        for s in planner.stations:
            color, icon = ('orange', 'bolt') if s.id in stop_ids else ('blue', 'plug')
            folium.Marker(
                [s.lat, s.lon],
                icon=folium.Icon(color=color, icon=icon, prefix='fa'),
                popup=f"{s.name} ({s.power_kw} kW)"
            ).add_to(station_cluster)

        # VẼ ĐƯỜNG ĐI OSRM (KHÔNG PHẢI CHIM BAY)
        folium.PolyLine(
            path['coords'],
            color='#2ecc71',
            weight=6,
            opacity=0.9,
            popup='Lộ trình OSRM'
        ).add_to(m)
        
        # Trạm thu phí
        for t in path.get('tolls', []):
            folium.Marker(
                [t['lat'], t['lon']],
                icon=folium.Icon(color='red', icon='money-bill', prefix='fa'),
                popup=f"{t['name']}: {t['charge']:,.0f}đ"
            ).add_to(m)

        # Start & End markers
        folium.Marker(start, icon=folium.Icon(color='green', icon='play', prefix='fa'), popup='Xuất phát').add_to(m)
        folium.Marker(end, icon=folium.Icon(color='black', icon='flag-checkered', prefix='fa'), popup='Đích').add_to(m)

        # Serialize stops
        path['stops'] = [{
            'station': {'id': s['station'].id, 'name': s['station'].name},
            'in': s['in'],
            'out': s['out']
        } for s in path.get('stops', [])]

        return jsonify({'success': True, 'route': path, 'map_html': m._repr_html_()})
    except Exception as e:
        import traceback
        print(traceback.format_exc())
        return jsonify({'success': False, 'error': str(e)})

if __name__ == "__main__":
    print("🚀 Server started on http://localhost:5000")
    app.run(port=5000, debug=True, use_reloader=False)