import tkinter as tk
from tkinter import ttk, messagebox
import numpy as np
from typing import Tuple, Dict, List, Optional

class CoordinateConverter:
    def __init__(self):
        # RMF to Mir reference points for each floor
        # Format: 'floor_name': {
        #     'rmf': [[x1, y1], [x2, y2], [x3, y3]],
        #     'mir': [[px1, py1], [px2, py2], [px3, py3]]
        # }
        self.reference_coords = {
            'OT_L3': {
                'rmf':[[209.438, -27.625], [205.491, -71.670], [153.034, -71.707]],
                'mir':[[76.200, 71.050], [33.450, 74.900], [33.750, 126.250]]
            },  
            'B1': {
                'rmf': [[175.3847, -47.6603], [172.2227, -141.3695], [164.1740, -103.8571]],
                'mir': [[132.650, 22.400], [39.225, 24.994], [76.615, 33.718]]
            },
            'B2': {
                'rmf': [[149.5797, -110.5624], [175.6588, -47.5325], [72.1535, -49.5625]],
                'mir': [[99.518, 39.744], [162.55, 13.834], [159.87, 117.292]]
            },
            'L1': {
                'rmf': [[164.8945, -109.2172], [175.6426, -47.5718], [192.1208, -91.3141]],
                'mir': [[26.261, 70.566], [88.148, 59.286], [44.522, 42.599]]
            },
            'L2': {
                'rmf': [[175.653, -47.5522], [72.7109, -49.6085], [169.6185, -111.9243], [174.9381, -111.8349]],
                'mir': [[15.41, 45.132], [118.250, 46.0], [21.670, 109.198], [16.2, 109.307]]
            },
            'L3': {
                'rmf': [[169.6292, -111.8879], [174.9682, -111.8584], [178.4488, -121.4449]],
                'mir': [[9.6, 72.139], [14.996, 72.139], [18.302, 62.317]]
            },
            
            'L5': {
                'rmf': [[169.648, -111.8731], [174.9248, -111.8283], [184.4053, -129.8055]],
                'mir': [[68.25, 75.450], [73.75, 75.35], [83.4, 57.150]]
            },
            'L6': {
                'rmf': [[169.6317, -111.8995], [174.9481, -111.8387], [160.1837, -129.5498]],
                'mir': [[22.350, 75.30], [27.9, 75.45], [12.738, 57.003]]
            },
            'L7': {
                'rmf': [[169.6101, -111.9113], [174.9679, -111.8235], [184.5126, -130.1808]],
                'mir': [[28.30, 28.450], [33.65, 28.40], [43.3, 10.370]]
            },
            'L8': {
                'rmf': [[169.6544, -111.9452], [174.9554, -111.452], [184.4565, -130.0785]],
                'mir': [[28.30, 28.050], [33.7, 28.00], [43.23, 10.00]]
            },
            'L9': {
                'rmf': [[169.6392, -111.9161], [174.9428, -111.9161], [184.5302, -129.9543]],
                'mir': [[29.603, 39.578], [35.091, 39.388], [44.650, 21.280]]
            },
            'L10': {
                'rmf': [[169.6230, -111.9260], [174.9929, -111.8982], [184.3694, -129.9556]],
                'mir': [[28.261, 28.752], [33.613, 28.610], [43.070, 10.650]]
            },
            'L11': {
                'rmf': [[169.6194, -111.9145], [174.9587, -111.9145], [184.4665, -130.1879]],
                'mir': [[28.26, 40.377], [33.692, 40.241], [43.000, 22.000]]
            },
            'L12': {
                'rmf': [[169.653, -111.886], [174.954, -111.858], [184.475, -130.040]],
                'mir': [[28.34, 39.72], [33.750, 39.500], [43.150, 21.5]]
            },
            'L13': {
                'rmf': [[169.631, -111.885], [174.944, -111.856], [184.42, -129.861]],
                'mir': [[28.25, 33.40], [33.650, 33.400], [43.2, 15.45]]
            },
            'CGHL3New': {
                'rmf': [[266.3711, -194.271], [267.1821, -172.6106], [235.2491, -174.5367], [329.1557, -159.7022]],
                #'mir': [[57.8, 22.3], [58.65, 45.25],[24.89, 43.25], [124.35, 59]]
                'mir': [[123.075, 22.3], [123.925, 45.25], [90.165, 43.25], [189.625, 59]] 
            }
        }
        
        # RMF to Pixel reference points for each floor
        # Format: 'floor_name': {
        #     'rmf': [[x1, y1], [x2, y2], [x3, y3]],
        #     'pixel': [[px1, py1], [px2, py2], [px3, py3]]
        # }
        self.rmf_pixel_refs = {
            'OT_L3': {
                'rmf':[[209.438, -27.625], [205.491, -71.670], [153.034, -71.707]],
                'pixel':[[2209.5920, 463.6120], [2102.0710, 1657.1730], [680.3710, 1658.7190]]
            },  
            'B2': {
                'rmf': [[69.7200, -49.5625], [168.8430, -32.9335], [138.9939, -113.0771]],
                'pixel': [[1719.2100, 1222.6240], [4163.5220, 812.4830], [3427.2740, 2788.5020]]
            },
            'B1': {
                'rmf': [[63.6944, -45.6184], [175.6281, -47.4888], [161.9601, -143.1647]],
                'pixel': [[328.3435, 425.4689], [1106.1920, 438.3580], [1011.0560, 1103.0000]]
            },
            'L1': {
                'rmf': [[71.1609, -46.2907], [175.6426, -47.5093], [164.8945, -109.2172], [140.1146, -112.5948]],
                'pixel': [[1327.8461, 919.3567], [4671.1840, 958.9270], [4327.7480, 2933.6940], [2762.8660, 2602.2610]]
            },
            'L2': {
                'rmf': [[72.1662, -49.5191], [175.6086, -47.5075], [172.6135, -120.7755]],
                'pixel': [[1242.5770, 1191.9860], [3556.7460, 1146.9280], [3489.5720, 2785.9750]]
            },
            'L3': {
                'rmf': [[61.2866, -44.3987], [193.7578, -44.3987], [193.7578, -131.1200]],
                'pixel': [[1020.7500, 967.0210], [5511.1230, 967.0210], [5511.1230, 3907.0090]]
            },
            
            'L5': {
                'rmf': [[60.8012, -42.8265], [226.8886, -42.8265], [226.8886, -153.32789]],
                'pixel': [[867.1800, 1044.8460], [4581.2490, 1044.8460], [4581.2490, 3515.2520]]
            },
            'L6': {
                'rmf': [[123.5767, -62.1686], [221.2765, -62.1686], [220.9423, -150.5723]],
                'pixel': [[193.9460, 23.9280], [3409.3470, 23.9280], [3398.0600, 2933.8340]]
            },
            
            'CGHL3New': {
                'rmf':
                    [[291.7822, -212.7299],   # MC_L3_Lift
                    [315.5366, -173.7863],   # Transform_WP_Orig_2
                    [275.6467, -174.9024]],   # Transform_WP_Orig_1

                'pixel':
                    [[10953.4200, 8522.7620], # MC_L3_Lift
                    [11932.4910, 6917.6880], # Transform_WP_Orig_2
                    [10288.2380, 6963.1790]] # Transform_WP_Orig_1
            },

        }
        
        # Calculate transformation matrices
        self.mir_to_rmf_transforms = {}
        self.rmf_to_mir_transforms = {}
        self.rmf_to_pixel_transforms = {}
        self.pixel_to_rmf_transforms = {}
        
        self._calculate_transforms()
    
    def _calculate_transforms(self):
        """Calculate affine transformation matrices for all coordinate conversions"""
        
        for floor, coords in self.reference_coords.items():
            mir_points = np.array(coords['mir'])
            rmf_points = np.array(coords['rmf'])
            
            n_points = min(3, len(mir_points))
            mir_subset = mir_points[:n_points]
            rmf_subset = rmf_points[:n_points]
            
            self.mir_to_rmf_transforms[floor] = self._calculate_affine_transform(mir_subset, rmf_subset)
            self.rmf_to_mir_transforms[floor] = self._calculate_affine_transform(rmf_subset, mir_subset)
        
        for floor, coords in self.rmf_pixel_refs.items():
            rmf_points = np.array(coords['rmf'])
            pixel_points = np.array(coords['pixel'])
            
            self.rmf_to_pixel_transforms[floor] = self._calculate_affine_transform(rmf_points, pixel_points)
            self.pixel_to_rmf_transforms[floor] = self._calculate_affine_transform(pixel_points, rmf_points)
    
    def _calculate_affine_transform(self, source_points: np.ndarray, target_points: np.ndarray) -> np.ndarray:
        """Calculate affine transformation matrix from source to target points"""
        n_points = len(source_points)
        
        A = np.zeros((2 * n_points, 6))
        b = np.zeros(2 * n_points)
        
        for i in range(n_points):
            A[2*i] = [source_points[i, 0], source_points[i, 1], 1, 0, 0, 0]
            A[2*i + 1] = [0, 0, 0, source_points[i, 0], source_points[i, 1], 1]
            b[2*i] = target_points[i, 0]
            b[2*i + 1] = target_points[i, 1]
        
        params = np.linalg.lstsq(A, b, rcond=None)[0]
        
        return np.array([
            [params[0], params[1], params[2]],
            [params[3], params[4], params[5]],
            [0, 0, 1]
        ])
    
    def _apply_transform(self, point: Tuple[float, float], transform_matrix: np.ndarray) -> Tuple[float, float]:
        """Apply affine transformation to a point"""
        point_homogeneous = np.array([point[0], point[1], 1])
        transformed = transform_matrix @ point_homogeneous
        return (transformed[0], transformed[1])
    
    def mir_to_rmf(self, mir_x: float, mir_y: float, floor: str) -> Tuple[float, float]:
        """Convert MIR coordinates to RMF coordinates"""
        if floor not in self.mir_to_rmf_transforms:
            raise ValueError(f"Floor {floor} not found in MIR-RMF reference data")
        
        return self._apply_transform((mir_x, mir_y), self.mir_to_rmf_transforms[floor])
    
    def rmf_to_mir(self, rmf_x: float, rmf_y: float, floor: str) -> Tuple[float, float]:
        """Convert RMF coordinates to MIR coordinates"""
        if floor not in self.rmf_to_mir_transforms:
            raise ValueError(f"Floor {floor} not found in MIR-RMF reference data")
        
        return self._apply_transform((rmf_x, rmf_y), self.rmf_to_mir_transforms[floor])
    
    def rmf_to_pixel(self, rmf_x: float, rmf_y: float, floor: str) -> Tuple[float, float]:
        """Convert RMF coordinates to pixel coordinates"""
        if floor not in self.rmf_to_pixel_transforms:
            raise ValueError(f"Floor {floor} not found in RMF-Pixel reference data. Please add coordinates for this floor.")
        
        return self._apply_transform((rmf_x, rmf_y), self.rmf_to_pixel_transforms[floor])
    
    def pixel_to_rmf(self, pixel_x: float, pixel_y: float, floor: str) -> Tuple[float, float]:
        """Convert pixel coordinates to RMF coordinates"""
        if floor not in self.pixel_to_rmf_transforms:
            raise ValueError(f"Floor {floor} not found in RMF-Pixel reference data. Please add coordinates for this floor.")
        
        return self._apply_transform((pixel_x, pixel_y), self.pixel_to_rmf_transforms[floor])
    
    def mir_to_pixel(self, mir_x: float, mir_y: float, floor: str) -> Tuple[float, float]:
        """Convert MIR coordinates to pixel coordinates via RMF"""
        rmf_x, rmf_y = self.mir_to_rmf(mir_x, mir_y, floor)
        return self.rmf_to_pixel(rmf_x, rmf_y, floor)
    
    def pixel_to_mir(self, pixel_x: float, pixel_y: float, floor: str) -> Tuple[float, float]:
        """Convert pixel coordinates to MIR coordinates via RMF"""
        rmf_x, rmf_y = self.pixel_to_rmf(pixel_x, pixel_y, floor)
        return self.rmf_to_mir(rmf_x, rmf_y, floor)
    
    def get_available_floors_for_pixel_conversion(self) -> List[str]:
        """Get list of floors that have RMF-to-pixel conversion data"""
        return list(self.rmf_to_pixel_transforms.keys())
    
    def add_rmf_pixel_reference(self, floor: str, rmf_coords: List[List[float]], pixel_coords: List[List[float]]):
        """Add RMF-to-pixel reference coordinates for a floor and recalculate transforms"""
        self.rmf_pixel_refs[floor] = {
            'rmf': rmf_coords,
            'pixel': pixel_coords
        }
        
        rmf_points = np.array(rmf_coords)
        pixel_points = np.array(pixel_coords)
        
        self.rmf_to_pixel_transforms[floor] = self._calculate_affine_transform(rmf_points, pixel_points)
        self.pixel_to_rmf_transforms[floor] = self._calculate_affine_transform(pixel_points, rmf_points)

class CoordinateConverterGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("MIR-RMF-Pixel Coordinate Converter")
        self.root.geometry("700x600")
        
        self.converter = CoordinateConverter()
        
        self.setup_gui()
    
    def setup_gui(self):
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        

        ttk.Label(main_frame, text="Floor:").grid(row=0, column=0, sticky=tk.W, pady=5)
        self.floor_var = tk.StringVar(value="B1")
        floor_combo = ttk.Combobox(main_frame, textvariable=self.floor_var, 
                                  values=list(self.converter.reference_coords.keys()),
                                  state="readonly", width=10)
        floor_combo.grid(row=0, column=1, sticky=tk.W, pady=5)
        

        self.status_label = ttk.Label(main_frame, text="", foreground="blue")
        self.status_label.grid(row=0, column=2, sticky=tk.W, padx=(20, 0), pady=5)
        
        floor_combo.bind('<<ComboboxSelected>>', self.update_status)
        self.update_status()
        
        input_frame = ttk.LabelFrame(main_frame, text="Input Coordinates", padding="10")
        input_frame.grid(row=1, column=0, columnspan=4, sticky=(tk.W, tk.E), pady=10)
        
        ttk.Label(input_frame, text="Input Type:").grid(row=0, column=0, sticky=tk.W, pady=5)
        self.input_type = tk.StringVar(value="MIR")
        input_type_combo = ttk.Combobox(input_frame, textvariable=self.input_type,
                                       values=["MIR", "RMF", "Pixel"], state="readonly", width=10)
        input_type_combo.grid(row=0, column=1, sticky=tk.W, pady=5)
        
        ttk.Label(input_frame, text="X:").grid(row=1, column=0, sticky=tk.W, pady=5)
        self.x_var = tk.StringVar()
        x_entry = ttk.Entry(input_frame, textvariable=self.x_var, width=15)
        x_entry.grid(row=1, column=1, sticky=tk.W, pady=5)
        
        ttk.Label(input_frame, text="Y:").grid(row=2, column=0, sticky=tk.W, pady=5)
        self.y_var = tk.StringVar()
        y_entry = ttk.Entry(input_frame, textvariable=self.y_var, width=15)
        y_entry.grid(row=2, column=1, sticky=tk.W, pady=5)
        
        convert_btn = ttk.Button(input_frame, text="Convert", command=self.convert_coordinates)
        convert_btn.grid(row=3, column=0, columnspan=2, pady=10)
        
        results_frame = ttk.LabelFrame(main_frame, text="Coordinate Results", padding="10")
        results_frame.grid(row=2, column=0, columnspan=4, sticky=(tk.W, tk.E), pady=10)
        
        mir_frame = ttk.LabelFrame(results_frame, text="MIR Coordinates", padding="10")
        mir_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S), padx=5)
        
        ttk.Label(mir_frame, text="X:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.mir_x_var = tk.StringVar()
        self.mir_x_entry = ttk.Entry(mir_frame, textvariable=self.mir_x_var, width=15, state="readonly")
        self.mir_x_entry.grid(row=0, column=1, sticky=(tk.W, tk.E), pady=2, padx=5)
        
        ttk.Label(mir_frame, text="Y:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.mir_y_var = tk.StringVar()
        self.mir_y_entry = ttk.Entry(mir_frame, textvariable=self.mir_y_var, width=15, state="readonly")
        self.mir_y_entry.grid(row=1, column=1, sticky=(tk.W, tk.E), pady=2, padx=5)
        
        ttk.Button(mir_frame, text="Copy X", command=lambda: self.copy_to_clipboard(self.mir_x_var.get())).grid(row=0, column=2, padx=2)
        ttk.Button(mir_frame, text="Copy Y", command=lambda: self.copy_to_clipboard(self.mir_y_var.get())).grid(row=1, column=2, padx=2)
        ttk.Button(mir_frame, text="Copy Both", command=lambda: self.copy_to_clipboard(f"{self.mir_x_var.get()}, {self.mir_y_var.get()}")).grid(row=2, column=0, columnspan=3, pady=5)
        
        rmf_frame = ttk.LabelFrame(results_frame, text="RMF Coordinates", padding="10")
        rmf_frame.grid(row=0, column=1, sticky=(tk.W, tk.E, tk.N, tk.S), padx=5)
        
        ttk.Label(rmf_frame, text="X:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.rmf_x_var = tk.StringVar()
        self.rmf_x_entry = ttk.Entry(rmf_frame, textvariable=self.rmf_x_var, width=15, state="readonly")
        self.rmf_x_entry.grid(row=0, column=1, sticky=(tk.W, tk.E), pady=2, padx=5)
        
        ttk.Label(rmf_frame, text="Y:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.rmf_y_var = tk.StringVar()
        self.rmf_y_entry = ttk.Entry(rmf_frame, textvariable=self.rmf_y_var, width=15, state="readonly")
        self.rmf_y_entry.grid(row=1, column=1, sticky=(tk.W, tk.E), pady=2, padx=5)
        
        ttk.Button(rmf_frame, text="Copy X", command=lambda: self.copy_to_clipboard(self.rmf_x_var.get())).grid(row=0, column=2, padx=2)
        ttk.Button(rmf_frame, text="Copy Y", command=lambda: self.copy_to_clipboard(self.rmf_y_var.get())).grid(row=1, column=2, padx=2)
        ttk.Button(rmf_frame, text="Copy Both", command=lambda: self.copy_to_clipboard(f"{self.rmf_x_var.get()}, {self.rmf_y_var.get()}")).grid(row=2, column=0, columnspan=3, pady=5)
        
        pixel_frame = ttk.LabelFrame(results_frame, text="Pixel Coordinates", padding="10")
        pixel_frame.grid(row=0, column=2, sticky=(tk.W, tk.E, tk.N, tk.S), padx=5)
        
        ttk.Label(pixel_frame, text="X:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.pixel_x_var = tk.StringVar()
        self.pixel_x_entry = ttk.Entry(pixel_frame, textvariable=self.pixel_x_var, width=15, state="readonly")
        self.pixel_x_entry.grid(row=0, column=1, sticky=(tk.W, tk.E), pady=2, padx=5)
        
        ttk.Label(pixel_frame, text="Y:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.pixel_y_var = tk.StringVar()
        self.pixel_y_entry = ttk.Entry(pixel_frame, textvariable=self.pixel_y_var, width=15, state="readonly")
        self.pixel_y_entry.grid(row=1, column=1, sticky=(tk.W, tk.E), pady=2, padx=5)
        
        ttk.Button(pixel_frame, text="Copy X", command=lambda: self.copy_to_clipboard(self.pixel_x_var.get())).grid(row=0, column=2, padx=2)
        ttk.Button(pixel_frame, text="Copy Y", command=lambda: self.copy_to_clipboard(self.pixel_y_var.get())).grid(row=1, column=2, padx=2)
        ttk.Button(pixel_frame, text="Copy Both", command=lambda: self.copy_to_clipboard(f"{self.pixel_x_var.get()}, {self.pixel_y_var.get()}")).grid(row=2, column=0, columnspan=3, pady=5)
        
        info_frame = ttk.LabelFrame(main_frame, text="Information", padding="10")
        info_frame.grid(row=3, column=0, columnspan=4, sticky=(tk.W, tk.E), pady=10)
        
        self.info_text = tk.Text(info_frame, height=6, width=80)
        info_scrollbar = ttk.Scrollbar(info_frame, orient="vertical", command=self.info_text.yview)
        self.info_text.configure(yscrollcommand=info_scrollbar.set)
        
        self.info_text.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        info_scrollbar.grid(row=0, column=1, sticky=(tk.N, tk.S))
        
        button_frame = ttk.Frame(main_frame)
        button_frame.grid(row=4, column=0, columnspan=4, pady=10)
        
        clear_btn = ttk.Button(button_frame, text="Clear All", command=self.clear_results)
        clear_btn.grid(row=0, column=0, padx=5)
        
        floors_btn = ttk.Button(button_frame, text="Show Available Floors", command=self.show_available_floors)
        floors_btn.grid(row=0, column=1, padx=5)
        
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        main_frame.columnconfigure(3, weight=1)
        main_frame.rowconfigure(3, weight=1)
        results_frame.columnconfigure(0, weight=1)
        results_frame.columnconfigure(1, weight=1)
        results_frame.columnconfigure(2, weight=1)
        results_frame.rowconfigure(0, weight=1)
        info_frame.columnconfigure(0, weight=1)
        info_frame.rowconfigure(0, weight=1)
        
        mir_frame.columnconfigure(1, weight=1)
        rmf_frame.columnconfigure(1, weight=1)
        pixel_frame.columnconfigure(1, weight=1)
        
        # self.show_initial_info()
    
    def update_status(self, event=None):
        """Update the status label based on current floor selection"""
        floor = self.floor_var.get()
        available_floors = self.converter.get_available_floors_for_pixel_conversion()
        
        if floor in available_floors:
            self.status_label.config(text="✓ Pixel conversion available", foreground="green")
        else:
            self.status_label.config(text="⚠ Pixel conversion not available", foreground="orange")
    
    def copy_to_clipboard(self, text):
        """Copy text to clipboard"""
        if text and text.strip():
            self.root.clipboard_clear()
            self.root.clipboard_append(text)
            self.info_text.insert(tk.END, f"Copied to clipboard: {text}\n")
            self.info_text.see(tk.END)
        else:
            self.info_text.insert(tk.END, "No value to copy\n")
            self.info_text.see(tk.END)
    
#     def show_initial_info(self):
#         """Show initial information about the converter"""
#         self.info_text.insert(tk.END, info_text)
    
    def show_available_floors(self):
        """Show which floors have pixel conversion data available"""
        available_floors = self.converter.get_available_floors_for_pixel_conversion()
        all_floors = list(self.converter.reference_coords.keys())
        
        self.info_text.insert(tk.END, f"\n{'='*60}\n")
        self.info_text.insert(tk.END, "FLOOR STATUS SUMMARY:\n")
        self.info_text.insert(tk.END, f"{'='*60}\n")
        
        self.info_text.insert(tk.END, f"Floors with pixel conversion data: {', '.join(available_floors)}\n")
        
        missing_floors = [floor for floor in all_floors if floor not in available_floors]
        if missing_floors:
            self.info_text.insert(tk.END, f"Floors missing pixel conversion data: {', '.join(missing_floors)}\n")
        
        self.info_text.insert(tk.END, f"\nTotal floors: {len(all_floors)}\n")
        self.info_text.insert(tk.END, f"Floors with pixel data: {len(available_floors)}\n")
        self.info_text.insert(tk.END, f"Floors missing pixel data: {len(missing_floors)}\n")
        
        self.info_text.see(tk.END)
    
    def convert_coordinates(self):
        try:
            x_input = float(self.x_var.get())
            y_input = float(self.y_var.get())
            floor = self.floor_var.get()
            input_type = self.input_type.get()
            
            self.clear_coordinate_boxes()
            
            pixel_available = floor in self.converter.get_available_floors_for_pixel_conversion()
            
            if input_type == "MIR":
                self.mir_x_var.set(f"{x_input:.4f}")
                self.mir_y_var.set(f"{y_input:.4f}")
                
                rmf_x, rmf_y = self.converter.mir_to_rmf(x_input, y_input, floor)
                self.rmf_x_var.set(f"{rmf_x:.4f}")
                self.rmf_y_var.set(f"{rmf_y:.4f}")
                
                if pixel_available:
                    pixel_x, pixel_y = self.converter.mir_to_pixel(x_input, y_input, floor)
                    self.pixel_x_var.set(f"{pixel_x:.4f}")
                    self.pixel_y_var.set(f"{pixel_y:.4f}")
                else:
                    self.pixel_x_var.set("N/A")
                    self.pixel_y_var.set("N/A")
                    self.info_text.insert(tk.END, f"Pixel conversion not available for floor {floor}\n")
                
            elif input_type == "RMF":
                self.rmf_x_var.set(f"{x_input:.4f}")
                self.rmf_y_var.set(f"{y_input:.4f}")
                
                mir_x, mir_y = self.converter.rmf_to_mir(x_input, y_input, floor)
                self.mir_x_var.set(f"{mir_x:.4f}")
                self.mir_y_var.set(f"{mir_y:.4f}")
                
                if pixel_available:
                    pixel_x, pixel_y = self.converter.rmf_to_pixel(x_input, y_input, floor)
                    self.pixel_x_var.set(f"{pixel_x:.4f}")
                    self.pixel_y_var.set(f"{pixel_y:.4f}")
                else:
                    self.pixel_x_var.set("N/A")
                    self.pixel_y_var.set("N/A")
                    self.info_text.insert(tk.END, f"Pixel conversion not available for floor {floor}\n")
                
            elif input_type == "Pixel":
                if pixel_available:
                    self.pixel_x_var.set(f"{x_input:.4f}")
                    self.pixel_y_var.set(f"{y_input:.4f}")
                    
                    rmf_x, rmf_y = self.converter.pixel_to_rmf(x_input, y_input, floor)
                    self.rmf_x_var.set(f"{rmf_x:.4f}")
                    self.rmf_y_var.set(f"{rmf_y:.4f}")
                    
                    mir_x, mir_y = self.converter.pixel_to_mir(x_input, y_input, floor)
                    self.mir_x_var.set(f"{mir_x:.4f}")
                    self.mir_y_var.set(f"{mir_y:.4f}")
                else:
                    self.info_text.insert(tk.END, f"Pixel conversion not available for floor {floor}\n")
                    self.info_text.insert(tk.END, f"Cannot convert from pixel coordinates - missing reference data\n")
            
            self.info_text.insert(tk.END, f"Converted {input_type} ({x_input}, {y_input}) on floor {floor}\n")
            
            self.info_text.see(tk.END)
            
        except ValueError as e:
            if "could not convert string to float" in str(e):
                messagebox.showerror("Input Error", "Please enter valid numeric coordinates.")
            else:
                messagebox.showerror("Conversion Error", str(e))
        except Exception as e:
            messagebox.showerror("Error", f"An error occurred: {str(e)}")
    
    def clear_coordinate_boxes(self):
        """Clear all coordinate result boxes"""
        self.mir_x_var.set("")
        self.mir_y_var.set("")
        self.rmf_x_var.set("")
        self.rmf_y_var.set("")
        self.pixel_x_var.set("")
        self.pixel_y_var.set("")
    
    def clear_results(self):
        self.clear_coordinate_boxes()
        self.info_text.delete(1.0, tk.END)
        # self.show_initial_info()

def main():
    root = tk.Tk()
    app = CoordinateConverterGUI(root)
    root.mainloop()

if __name__ == "__main__":
    main()