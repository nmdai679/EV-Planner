import requests
from heapq import heappush, heappop
import polyline
from scipy.spatial import cKDTree
import numpy as np

from models import ChargingStation, TramThuPhi, EVConfig, AStarNode  # AStarNode không dùng nữa nhưng cứ để cũng không sao
from utils import haversine, simplify_coords
from data_loader import load_data


class EVRoutePlanner:
    def __init__(self):
        # 1. LOAD DỮ LIỆU NGAY KHI KHỞI TẠO
        self.stations, self.tolls, self.highways = load_data()

        # 2. KD-Tree trạm sạc
        if self.stations:
            self.station_coords = np.array([(s.lat, s.lon) for s in self.stations])
            self.station_tree = cKDTree(self.station_coords)
        else:
            self.station_coords = None
            self.station_tree = None

        # 3. KD-Tree trạm thu phí
        if self.tolls:
            self.toll_coords = np.array([(t.lat, t.lon) for t in self.tolls])
            self.toll_tree = cKDTree(self.toll_coords)
        else:
            self.toll_coords = None
            self.toll_tree = None

        # Cache để giảm gọi API
        self.cache_geo = {}
        self.cache_routes = {}

    # ---------------------- TIỆN ÍCH CƠ BẢN ---------------------- #

    def dist(self, p1, p2):
        """Khoảng cách Haversine (km) giữa 2 điểm (lat, lon)."""
        return haversine(p1, p2)

    def geocode(self, query):
        """Geocode địa danh → (lat, lon), chỉ trong VN."""
        if query in self.cache_geo:
            return self.cache_geo[query]
        try:
            r = requests.get(
                "https://nominatim.openstreetmap.org/search",
                params={
                    "q": query,
                    "countrycodes": "vn",
                    "format": "json",
                    "limit": 1,
                },
                headers={"User-Agent": "EVApp"},
                timeout=5,
            ).json()
            if r:
                res = (float(r[0]["lat"]), float(r[0]["lon"]))
                self.cache_geo[query] = res
                return res
        except Exception:
            pass
        return None

    # ---------------------- TRẠM THU PHÍ ---------------------- #

    def route_passes_through_tolls(self, coords):
        """
        Kiểm tra route có đi qua trạm thu phí không bằng KD-Tree.
        Trả về list các TramThuPhi nằm gần polyline.
        """
        if not coords or len(coords) < 2 or self.toll_tree is None:
            return []

        # Lấy mẫu điểm để check (tối ưu hiệu năng)
        sampled = coords[:: max(1, len(coords) // 200)]
        radius_deg = 0.1 / 111.0  # ~100m

        indices_list = self.toll_tree.query_ball_point(sampled, r=radius_deg)
        found_indices = set()
        for indices in indices_list:
            found_indices.update(indices)

        return [self.tolls[i] for i in found_indices]

    def is_near_toll(self, pos, radius_km=1.0):
        """Kiểm tra nhanh bằng KD-Tree xem pos có gần trạm thu phí không."""
        if self.toll_tree is None:
            return False
        radius_deg = radius_km / 111.0
        indexes = self.toll_tree.query_ball_point(pos, radius_deg)
        return len(indexes) > 0

    # ---------------------- CAO TỐC ---------------------- #

    def is_on_highway(self, station_pos):
        """Kiểm tra trạm sạc có nằm trên (hoặc rất gần) cao tốc không."""
        if not self.highways:
            return False

        for hw in self.highways:
            # Giả định hw.coordinates là list (lat, lon)
            if any(self.dist(station_pos, hw_point) < 1.0 for hw_point in hw.coordinates):
                return True
        return False

    # ---------------------- OSRM ROUTING CƠ BẢN ---------------------- #

    def get_route_osrm(self, start, end, avoid_highways=False, avoid_tolls=False, retries=2):
        """
        Lấy route từ OSRM. Có exclude=motorway nếu avoid_highways.
        avoid_tolls chỉ dùng để ĐÁNH DẤU has_tolls (không ép OSRM né trạm thu phí).
        Nếu OSRM lỗi thì fallback đường chim bay * 1.4.
        """

        def process_response(response_json):
            if response_json.get("code") != "Ok" or not response_json.get("routes"):
                return None
            route = response_json["routes"][0]
            geometry = route.get("geometry", "")
            if not geometry:
                return None
            coords = polyline.decode(geometry)
            if len(coords) < 2:
                return None

            result = {
                "distance": route["distance"] / 1000.0,  # km
                "duration": route["duration"] / 3600.0,  # giờ
                "coords": coords,
                "has_tolls": False,
                "toll_count": 0,
            }

            if avoid_tolls and self.toll_tree is not None:
                tolls_on_route = self.route_passes_through_tolls(coords)
                if tolls_on_route:
                    result["has_tolls"] = True
                    result["toll_count"] = len(tolls_on_route)

            return result

        def do_request(url, retries_):
            last_json = None
            for _ in range(max(1, retries_)):
                try:
                    r = requests.get(url, timeout=5)
                    if r.status_code == 200:
                        last_json = r.json()
                        break
                except Exception:
                    continue
            return last_json

        # Cache key
        key = (
            round(start[0], 4),
            round(start[1], 4),
            round(end[0], 4),
            round(end[1], 4),
            avoid_highways,
            avoid_tolls,
        )
        if key in self.cache_routes:
            return self.cache_routes[key]

        base_url = (
            f"https://routing.openstreetmap.de/routed-car/route/v1/driving/"
            f"{start[1]},{start[0]};{end[1]},{end[0]}"
        )
        base_params = "?overview=full&geometries=polyline&steps=false"

        params = base_params
        if avoid_highways:
            params += "&exclude=motorway"

        best_route = None

        # 1. Thử với (hoặc không) exclude=motorway
        json_main = do_request(base_url + params, retries)
        if json_main:
            best_route = process_response(json_main)

        # 2. Nếu tránh cao tốc mà không ra route, thử lại đường thường
        if not best_route and avoid_highways:
            json_fallback = do_request(base_url + base_params, retries)
            if json_fallback:
                best_route = process_response(json_fallback)

        # 3. Nếu vẫn fail → fallback đường chim bay
        if best_route:
            self.cache_routes[key] = best_route
            return best_route

        d = self.dist(start, end) * 1.4
        fallback_route = {
            "distance": d,
            "duration": d / 50.0,  # giả sử 50km/h
            "coords": [start, end],
            "has_tolls": False,
            "toll_count": 0,
        }
        self.cache_routes[key] = fallback_route
        return fallback_route

    # ---------------------- XÂY ĐỒ THỊ DỌC THEO LỘ TRÌNH OSRM ---------------------- #

    def _build_route_nodes(self, start, end, cfg: EVConfig, opts):
        """
        1. Gọi OSRM 1 lần để lấy polyline từ start → end.
        2. Dọc theo polyline, tìm trạm sạc nằm trong hành lang (vd 10km).
        3. Tạo danh sách node (start, các station, end) theo thứ tự A → B.
        """
        avoid_highways = opts.get("avoid_highways", False)

        base_route = self.get_route_osrm(
            start,
            end,
            avoid_highways=avoid_highways,
            avoid_tolls=False,  # không cần check toll ở bước này
        )
        if not base_route or not base_route.get("coords"):
            return None

        route_coords = base_route["coords"]
        if len(route_coords) < 2:
            return None

        # Tính cumulative distance dọc theo polyline, scale về đúng distance OSRM
        raw_cum = [0.0]
        total_raw = 0.0
        for i in range(len(route_coords) - 1):
            d = self.dist(route_coords[i], route_coords[i + 1])
            total_raw += d
            raw_cum.append(total_raw)

        if total_raw > 0:
            scale = base_route["distance"] / total_raw
            cum_dist = [d * scale for d in raw_cum]
        else:
            cum_dist = raw_cum

        total_route_dist = cum_dist[-1]

        # KD-Tree trên polyline để nhanh chóng tìm điểm gần nhất trên đường
        route_arr = np.array(route_coords)
        route_tree = cKDTree(route_arr)

        corridor_radius_km = opts.get("corridor_radius_km", 10.0)
        corridor_radius_deg = corridor_radius_km / 111.0

        nodes = []

        # Node start
        nodes.append(
            {
                "kind": "start",
                "lat": start[0],
                "lon": start[1],
                "route_idx": 0,
                "route_dist": 0.0,
                "station": None,
            }
        )

        # Các trạm sạc nằm gần lộ trình
        for st in self.stations:
            if avoid_highways and self.is_on_highway((st.lat, st.lon)):
                continue
            try:
                dist_deg, idx = route_tree.query(
                    (st.lat, st.lon), distance_upper_bound=corridor_radius_deg
                )
            except Exception:
                continue

            if np.isinf(dist_deg):
                continue

            lateral_km = dist_deg * 111.0
            if lateral_km > corridor_radius_km:
                continue

            idx_int = int(idx)
            if idx_int < 0 or idx_int >= len(cum_dist):
                continue

            route_dist = cum_dist[idx_int]
            nodes.append(
                {
                    "kind": "station",
                    "lat": st.lat,
                    "lon": st.lon,
                    "route_idx": idx_int,
                    "route_dist": route_dist,
                    "station": st,
                }
            )

        # Node end
        nodes.append(
            {
                "kind": "end",
                "lat": end[0],
                "lon": end[1],
                "route_idx": len(route_coords) - 1,
                "route_dist": total_route_dist,
                "station": None,
            }
        )

        # Sắp xếp node theo khoảng cách dọc đường
        nodes.sort(key=lambda n: n["route_dist"])
        for idx, n in enumerate(nodes):
            n["index"] = idx

        start_idx = next(i for i, n in enumerate(nodes) if n["kind"] == "start")
        end_idx = next(i for i, n in enumerate(nodes) if n["kind"] == "end")

        return {
            "nodes": nodes,
            "start_idx": start_idx,
            "end_idx": end_idx,
            "route_coords": route_coords,
        }

    # ---------------------- UNIFORM COST SEARCH TRÊN ĐỒ THỊ 1D ---------------------- #

    def solve_astar(self, start, end, cfg: EVConfig, opts):
        """
        Thực chất là Uniform Cost Search (Dijkstra) trên đồ thị 1D dọc theo lộ trình OSRM:
        - Node: start, các trạm sạc dọc đường, và end.
        - Cạnh i -> j (j > i) nếu xe đủ pin đi từ i tới j (xét tầm pin & ngưỡng an toàn).
        - cost = time / distance / cost (tuỳ priority).
        """
        graph = self._build_route_nodes(start, end, cfg, opts)
        if not graph:
            return None

        nodes = graph["nodes"]
        start_idx = graph["start_idx"]
        end_idx = graph["end_idx"]

        full_range_km = cfg.full_range_km
        safe = cfg.safe_battery_threshold
        priority = opts.get("priority", "time")
        avg_speed = opts.get("avg_speed_kmh", 60.0)

        N = len(nodes)
        if N < 2:
            return None

        # Tầm bay mỗi bước
        max_range_start = max(
            0.0, (cfg.current_battery_percent - safe) / 100.0 * full_range_km
        )
        # Sau khi dừng ở trạm thì luôn coi như sạc đầy 100%
        max_range_station = (100.0 - safe) / 100.0 * full_range_km

        # Build adjacency list: edges[i] = list[(j, seg_dist, drive_time, charge_time)]
        edges = [[] for _ in range(N)]

        for i, ni in enumerate(nodes):
            if ni["kind"] == "end":
                continue

            max_range = max_range_start if ni["kind"] == "start" else max_range_station

            for j in range(i + 1, N):
                nj = nodes[j]
                seg_dist = nj["route_dist"] - ni["route_dist"]
                if seg_dist <= 0:
                    continue
                # Các node sau càng xa hơn, nên nếu > max_range thì break
                if seg_dist > max_range + 1e-6:
                    break

                drive_time = seg_dist / avg_speed  # giờ
                charge_time = 0.0

                if nj["kind"] == "station":
                    st = nj["station"]
                    power = getattr(st, "power_kw", 0.0) or 60.0
                    # xấp xỉ: mỗi lần dừng sạc từ safe% -> 100%
                    energy_kwh = (100.0 - safe) / 100.0 * cfg.battery_capacity_kwh
                    charge_time = energy_kwh / power

                edges[i].append((j, seg_dist, drive_time, charge_time))

        # Dijkstra / UCS
        INF = float("inf")
        best = [INF] * N
        prev = [None] * N
        best[start_idx] = 0.0
        heap = [(0.0, start_idx)]

        while heap:
            cost, i = heappop(heap)
            if cost != best[i]:
                continue
            if i == end_idx:
                break

            for j, seg_dist, drive_time, charge_time in edges[i]:
                if priority == "time":
                    step_cost = drive_time + charge_time
                elif priority == "distance":
                    step_cost = seg_dist
                else:  # 'cost'
                    step_cost = seg_dist * 0.1 + charge_time

                new_cost = cost + step_cost
                if new_cost < best[j]:
                    best[j] = new_cost
                    prev[j] = (i, seg_dist, drive_time, charge_time)
                    heappush(heap, (new_cost, j))

        if best[end_idx] == INF:
            # Không tìm được chuỗi trạm sạc thỏa mãn tầm pin → thực sự là không khả thi
            return None

        # Truy vết đường đi (danh sách index node)
        path_indices = []
        cur = end_idx
        while cur is not None:
            path_indices.append(cur)
            if prev[cur] is None:
                break
            cur = prev[cur][0]
        path_indices.reverse()

        # Ghép thành kết quả cuối cùng (gọi lại OSRM cho từng đoạn)
        return self._assemble_result(nodes, path_indices, cfg, opts)

    # ---------------------- GHÉP KẾT QUẢ CUỐI CÙNG ---------------------- #

    def _assemble_result(self, nodes, path_indices, cfg: EVConfig, opts):
        """
        Dựa trên danh sách node đã chọn (start -> ... -> end),
        gọi OSRM cho từng đoạn để lấy polyline + thời gian thực, đồng thời
        tính lại:
            - tổng quãng đường
            - thời gian lái xe
            - thời gian sạc
            - thông tin các lần dừng sạc
            - trạm thu phí trên toàn tuyến
        """
        avoid_highways = opts.get("avoid_highways", False)
        avoid_tolls = opts.get("avoid_tolls", False)

        all_coords = []
        total_dist = 0.0
        total_time_drive = 0.0
        total_charge_time = 0.0
        stops_info = []

        kwh_per_km = cfg.battery_capacity_kwh / cfg.full_range_km
        safe = cfg.safe_battery_threshold

        bat = cfg.current_battery_percent

        # ----- Ghép các đoạn start -> ... -> end ----- #
        for idx_seg in range(len(path_indices) - 1):
            i = path_indices[idx_seg]
            j = path_indices[idx_seg + 1]
            ni = nodes[i]
            nj = nodes[j]

            p1 = (ni["lat"], ni["lon"])
            p2 = (nj["lat"], nj["lon"])

            seg_route = self.get_route_osrm(
                p1,
                p2,
                avoid_highways=avoid_highways,
                avoid_tolls=avoid_tolls,
            )

            if seg_route and seg_route.get("coords"):
                seg_coords = seg_route["coords"]
                if all_coords and seg_coords:
                    if self.dist(all_coords[-1], seg_coords[0]) < 0.001:
                        seg_coords = seg_coords[1:]
                all_coords.extend(seg_coords)
                seg_dist = seg_route["distance"]
                seg_time = seg_route["duration"]
            else:
                # Fallback
                seg_dist = self.dist(p1, p2)
                seg_time = seg_dist / 60.0
                if all_coords and self.dist(all_coords[-1], p1) < 0.001:
                    all_coords.append(p2)
                else:
                    all_coords.extend([p1, p2])

            total_dist += seg_dist
            total_time_drive += seg_time

            # Pin tiêu hao cho đoạn này
            energy_kwh = seg_dist * kwh_per_km
            energy_pct = (energy_kwh / cfg.battery_capacity_kwh) * 100.0
            bat_after_drive = bat - energy_pct
            if bat_after_drive < safe:
                bat_after_drive = max(bat_after_drive, safe)

            # Nếu node j là trạm sạc → sạc lên 100%
            if nj["kind"] == "station":
                station = nj["station"]
                power = getattr(station, "power_kw", 0.0) or 60.0
                charge_time = (
                    (100.0 - bat_after_drive)
                    / 100.0
                    * cfg.battery_capacity_kwh
                    / power
                )
                total_charge_time += charge_time

                stops_info.append(
                    {
                        "station": station,
                        "in": round(bat_after_drive, 1),
                        "out": 100.0,
                    }
                )

                bat = 100.0
            else:
                bat = bat_after_drive

        # Giảm bớt điểm polyline
        if len(all_coords) > 2:
            all_coords = simplify_coords(all_coords, epsilon=0.0003)

        # ----- Tính trạm thu phí & phí cầu đường ----- #
        path_tolls = []
        toll_cost = 0.0

        # Nếu người dùng chọn tránh trạm thu phí -> không tính & không vẽ marker
        if self.toll_tree is not None and not avoid_tolls:
            tolls_found = self.route_passes_through_tolls(all_coords)
            for toll in tolls_found:
                price = float(getattr(toll, "charge", 0.0) or 0.0)
                path_tolls.append(
                    {
                        "name": toll.name,
                        "charge": price,
                        "lat": toll.lat,
                        "lon": toll.lon,
                    }
                )
                toll_cost += price  # cộng dồn, có thể vẫn là 0 nếu JSON không có giá


        return {
            "coords": all_coords,
            "dist": total_dist,
            "time_drive": total_time_drive,
            "time_charge": total_charge_time,
            "total_time": total_time_drive + total_charge_time,
            "stops": stops_info,
            "tolls": path_tolls,
            "toll_cost": toll_cost,
            "final_bat": round(bat, 1),
        }
