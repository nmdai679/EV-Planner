import requests
from heapq import heappush, heappop
import folium
from folium.plugins import MarkerCluster
import polyline
from scipy.spatial import cKDTree
import numpy as np

from models import ChargingStation, TramThuPhi, EVConfig, AStarNode
from utils import haversine, simplify_coords
from data_loader import load_data

class EVRoutePlanner:
    def __init__(self):
        # 1. LOAD DỮ LIỆU NGAY KHI KHỞI TẠO
        self.stations, self.tolls, self.highways = load_data()
        
        # 2. Xây dựng cây tìm kiếm trạm sạc
        self.station_coords = np.array([(s.lat, s.lon) for s in self.stations])
        self.station_tree = cKDTree(self.station_coords)
        
        self.cache_geo = {}
        self.cache_routes = {}
        
        # 3. Xây dựng cây tìm kiếm trạm thu phí (nếu có)
        if self.tolls:
            self.toll_coords = np.array([(t.lat, t.lon) for t in self.tolls])
            self.toll_tree = cKDTree(self.toll_coords)
        else:
            self.toll_tree = None
   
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
        """Kiểm tra route có đi qua trạm thu phí không bằng KD-Tree"""
        if not coords or len(coords) < 2 or not self.toll_tree:
            return []
       
        # Lấy mẫu điểm để check (tối ưu hiệu năng)
        sampled = coords[::max(1, len(coords)//200)]
        radius_deg = 0.1 / 111.0 # Bán kính 100m
    
        indices_list = self.toll_tree.query_ball_point(sampled, r=radius_deg)
        found_indices = set()
        for indices in indices_list:
            found_indices.update(indices)
        
        return [self.tolls[i] for i in found_indices]
        
   
    def get_route_osrm(self, start, end, avoid_highways=False, avoid_tolls=False, retries=3):
        """Lấy route từ OSRM. Tự động fallback đường thường nếu lỗi."""
        
        def process_response(response_json):
            if response_json.get('code') != 'Ok' or not response_json.get('routes'):
                return None
            route = response_json['routes'][0]
            geometry = route.get('geometry', '')
            if not geometry: return None
            coords = polyline.decode(geometry)
            if len(coords) < 2: return None
            
            # GIỮ NGUYÊN GIÁ TRỊ THỰC
            result = {
                'distance': route['distance'] / 1000,   # km
                'duration': route['duration'] / 3600,   # giờ
                'coords': coords,
                'has_tolls': False,
                'toll_count': 0
            }
            
            if avoid_tolls:
                tolls_on_route = self.route_passes_through_tolls(coords)
                if tolls_on_route:
                    # Chỉ đánh dấu, KHÔNG sửa distance/duration ở đây để tính pin cho đúng
                    result['has_tolls'] = True
                    result['toll_count'] = len(tolls_on_route)
            return result

        key = (round(start[0],4), round(start[1],4), round(end[0],4), round(end[1],4), avoid_highways, avoid_tolls)
        if key in self.cache_routes: return self.cache_routes[key]

        # URL Server (Có thể đổi sang router.project-osrm.org nếu cần)
        base_url = f"https://routing.openstreetmap.de/routed-car/route/v1/driving/{start[1]},{start[0]};{end[1]},{end[0]}"
        base_params = "?overview=full&geometries=polyline&steps=false"
        
        current_params = base_params
        if avoid_highways: current_params += "&exclude=motorway"
            
        best_route = None
        try:
            r = requests.get(base_url + current_params, timeout=5)
            if r.status_code == 200:
                best_route = process_response(r.json())
        except: pass

        # Retry logic: Nếu lỗi và đang tránh cao tốc -> Thử lại đường thường
        if not best_route and avoid_highways:
            try:
                r = requests.get(base_url + base_params, timeout=5) 
                if r.status_code == 200:
                    best_route = process_response(r.json())
            except: pass

        if best_route:
            self.cache_routes[key] = best_route
            return best_route
            
        # Fallback đường chim bay
        d = self.dist(start, end) * 1.4
        return {
            'distance': d, 'duration': d / 50, 'coords': [start, end],
            'has_tolls': False, 'toll_count': 0
        }
    def is_near_toll(self, pos, radius_km=1.0):
        """Kiểm tra nhanh bằng KD-Tree"""
        if not self.toll_tree: return False
        radius_deg = radius_km / 111.0
        indexes = self.toll_tree.query_ball_point(pos, radius_deg)
        return len(indexes) > 0
    def is_on_highway(self, station_pos):
        """Kiểm tra trạm sạc có nằm trên cao tốc không"""
        for hw in self.highways:
            if any(self.dist(station_pos, hw_point) < 1.0 for hw_point in hw.coordinates):
                return True
        return False
    def find_reachable_stations(self, pos, end, curr_battery_pct, cfg, opts):
        """Logic SCAN & FILL CẢI TIẾN: Trừ hao khoảng cách đường bộ để tránh chọn trạm ảo"""
        if not self.station_tree: return []
        kwh_per_km = cfg.battery_capacity_kwh / cfg.full_range_km
        
        # 1. Tính tầm hoạt động KHẢ DỤNG
        usable_battery = max(0, curr_battery_pct - cfg.safe_battery_threshold)
        usable_range_km = (usable_battery / 100.0) * cfg.full_range_km
        
        # 2. Định nghĩa giới hạn "An toàn đường bộ" (Chìa khóa sửa lỗi)
        # Giả sử đường bộ dài hơn đường chim bay khoảng 1.35 lần
        # Ta chỉ ưu tiên check các trạm nằm trong phạm vi này trước.
        SAFE_AIR_LIMIT = usable_range_km / 1.35 

        # Quét bán kính rộng (1.5 lần tầm pin lý thuyết)
        search_radius_deg = ((curr_battery_pct / 100.0 * cfg.full_range_km) * 1.5) / 111.0
        indices = self.station_tree.query_ball_point(pos, search_radius_deg)
        
        potential_stations = []
        for i in indices:
            station = self.stations[i]
            dist_to_end = self.dist((station.lat, station.lon), end)
            dist_to_car = self.dist(pos, (station.lat, station.lon))
            
            potential_stations.append({
                'station': station, 
                'dist_to_end': dist_to_end, 
                'dist_to_car': dist_to_car
            })
            
        # --- LOGIC SẮP XẾP MỚI (FIX LỖI ĐI GIA LAI) ---
        def priority_key(item):
            # Nhóm 0: Chắc ăn (Khoảng cách chim bay < 75% tầm pin -> Khả năng cao đường bộ vẫn tới được)
            # Nhóm 1: Rủi ro (Khoảng cách chim bay sát nút -> Đường bộ dễ bị lố đà -> Fail)
            group = 0 if item['dist_to_car'] <= SAFE_AIR_LIMIT else 1
            return (group, item['dist_to_end']) 

        potential_stations.sort(key=priority_key)
        # ---------------------------------------------
        
        valid_candidates = []
        checks = 0
        MAX_CHECKS = 60 # Tăng thêm chút nữa cho chắc chắn
        
        for item in potential_stations:
            if len(valid_candidates) >= 5 or checks >= MAX_CHECKS: break
            
            # Lọc sơ bộ: Bỏ qua những trạm quá xa vời
            if item['dist_to_car'] > usable_range_km * 1.25: continue
            
            checks += 1
            try:
                # Gọi OSRM kiểm tra
                route = self.get_route_osrm(pos, (item['station'].lat, item['station'].lon), opts['avoid_highways'], opts['avoid_tolls'])
                if not route: continue

                dist_road = route['distance']
                battery_needed = (dist_road * kwh_per_km / cfg.battery_capacity_kwh) * 100
                
                # Check Pin thực tế
                if curr_battery_pct - battery_needed < cfg.safe_battery_threshold: continue
                
                # Phạt trạm thu phí
                astar_dist = dist_road + (100 if route.get('has_tolls') else 0)
                
                valid_candidates.append({
                    'station': item['station'],
                    'distance': astar_dist,
                    'heuristic': item['dist_to_end'],
                    'battery_cost': battery_needed
                })
            except: continue

        return sorted(valid_candidates, key=lambda x: x['distance'])
    def solve_astar(self, start, end, cfg: EVConfig, opts):
        open_set = []
        # Heap: (f_cost, g_cost, h_cost, position, battery, stops, waypoints)
        heappush(open_set, AStarNode(0, 0, 0, start, cfg.current_battery_percent, (), (start,)))
        
        visited = set()
        kwh_per_km = cfg.battery_capacity_kwh / cfg.full_range_km
       
        while open_set:
            current = heappop(open_set)
            
            # Làm tròn state để cache visited tốt hơn
            state = (round(current.position[0],4), round(current.position[1],4), round(current.battery_percent,1))
            if state in visited: continue
            visited.add(state)
           
            # 1. Thử đi thẳng tới đích
            route_to_goal = self.get_route_osrm(current.position, end, opts['avoid_highways'], opts['avoid_tolls'])
            dist_to_goal = route_to_goal['distance']
            battery_needed = (dist_to_goal * kwh_per_km / cfg.battery_capacity_kwh) * 100
           
            if current.battery_percent - battery_needed >= cfg.safe_battery_threshold:
                return self.build_final_path(current, end, cfg, opts)
           
            # 2. Tìm các trạm sạc tiếp theo
            reachable = self.find_reachable_stations(
                current.position, end, current.battery_percent, cfg, opts
            )
           
            for item in reachable:
                station = item['station']
                # Không quay lại trạm đã sạc
                if any(station.id == stop[0] for stop in current.charging_stops): continue 
                
                dist = item['distance']
                battery_cost = item['battery_cost']
                battery_after = current.battery_percent - battery_cost
                
                # Logic sạc pin: Thử sạc tới các mức cố định
                for add_percent in [20, 50, 80]: 
                    target_battery = min(100, battery_after + add_percent)
                    if target_battery <= battery_after + 5: continue # Sạc ít quá thì thôi
            
                    # Fix lỗi chia cho 0 nếu data trạm thiếu power_kw
                    power = getattr(station, 'power_kw', 0)
                    if power <= 0: power = 60.0 # Default fallback
                    
                    charge_time = ((target_battery - battery_after) / 100 * cfg.battery_capacity_kwh) / power
                    
                    # Tính G-Score (Cost)
                    if opts['priority'] == 'time':
                        # Quy đổi km ra giờ (giả sử 60km/h) + giờ sạc
                        step_cost = (dist / 60.0) + charge_time
                        h = item['heuristic'] / 60.0
                    elif opts['priority'] == 'distance':
                        step_cost = dist
                        h = item['heuristic']
                    else: # cost
                        step_cost = (dist * 0.1) + charge_time # Giả lập cost
                        h = item['heuristic'] * 0.1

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
        """Xây dựng đường đi cuối cùng"""
        waypoints = list(node.waypoints) + [end_pos]
        all_coords = []
        total_dist = 0
        total_time = 0
       
        for i in range(len(waypoints) - 1):
            route = self.get_route_osrm(waypoints[i], waypoints[i+1], opts['avoid_highways'], opts['avoid_tolls'])
            if route and route.get('coords'):
                segment = route['coords']
                # Nối điểm trơn tru
                if all_coords and segment:
                    if self.dist(all_coords[-1], segment[0]) < 0.001:
                        segment = segment[1:]
                all_coords.extend(segment)
                total_dist += route['distance']
                total_time += route['duration']
            else:
                # Fallback đoạn nhỏ
                all_coords.extend([waypoints[i], waypoints[i+1]])

        if len(all_coords) > 2:
            all_coords = simplify_coords(all_coords, epsilon=0.0003)
       
        stops_info = []
        total_charge_time = 0
        for station_id, battery_in, battery_out in node.charging_stops:
            station = next(s for s in self.stations if s.id == station_id)
            power = getattr(station, 'power_kw', 60.0)
            if power <= 0: power = 60.0
            
            charge_time = ((battery_out - battery_in) / 100 * cfg.battery_capacity_kwh) / power
            total_charge_time += charge_time
            stops_info.append({
                'station': station, 'in': round(battery_in,1), 'out': round(battery_out,1)
            })
       
        # Tính lại trạm thu phí trên toàn lộ trình
        path_tolls = []
        toll_cost = 0
        if self.toll_tree:
            tolls_found = self.route_passes_through_tolls(all_coords)
            for toll in tolls_found:
                path_tolls.append({
                    'name': toll.name, 'charge': toll.charge, 'lat': toll.lat, 'lon': toll.lon
                })
                toll_cost += toll.charge

        # Tính pin cuối cùng
        kwh_per_km = cfg.battery_capacity_kwh / cfg.full_range_km
        route_last = self.get_route_osrm(node.position, end_pos, opts['avoid_highways'], opts['avoid_tolls'])
        final_bat = node.battery_percent - (route_last['distance'] * kwh_per_km / cfg.battery_capacity_kwh * 100)

        return {
            'coords': all_coords,
            'dist': total_dist,
            'time_drive': total_time,
            'time_charge': total_charge_time,
            'total_time': total_time + total_charge_time,
            'stops': stops_info,
            'tolls': path_tolls,
            'toll_cost': toll_cost,
            'final_bat': round(final_bat, 1)
        }