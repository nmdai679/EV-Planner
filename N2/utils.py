from tkinter import Tk, filedialog
import math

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