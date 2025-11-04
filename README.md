## Cấu trúc project
Full_Project/
│
├── algorithms/
│ └── src/
│    └── line_extraction.py      # Thuật toán trích xuất đường thẳng (công việc tuần vừa rồi)
│    └── geometric_matching.py   # Bước 2 của workflow
│    └── icp_point2line.py       # Bước 3 của workflow
│
├── data/                       
│ └── scan0.txt 
│ └── scan10.txt 
│ └── scan18.txt 
│
├── test/
│ └── test_line_extraction.py    # File để chạy test kết quả thuật toán trích xuất đường thẳng.
│
└── README.md

## Workflow
     Line Extraction --> Geometric Matching --> ICP (point-to-line) --> ...


## Data
     Dữ liệu để test thuật toán hiện tại là dữ liệu thực tế lấy từ LiDAR, nhưng là dữ liệu tĩnh, được lưu lại ở từng vị trí khác nhau (theo thứ tự).
     Thuật toán line extraction được test với từng file dữ liệu (từng frame) bằng cách thay đổi đường dẫn trong hàm run_line_extraction_test ở file test_line_extraction.py

                    data_path = Path(__file__).parent.parent / "data" / "scan10.txt"


## Run test line extraction algorithm (kết quả công việc tuần 12/10/2025)
                    python3 -m test.test_line_extraction.py


## Bonus
     Có thể chạy thêm file test_icp_point2point.py để xem bản đồ thu được từ việc matching bộ dữ liệu chỉ bằng mỗi thuật toán ICP (point-to-point) (nghĩa là chỉ dùng mỗi bước thứ 3 trong workflow)

                    python3 -m test.point2point.py

     Các vector màu đỏ trong đồ thị kết quả thể hiện cho các vị trí tuyệt đối (x, y, theta) trong không gian bản đồ (cũng là các vị trí và hướng đặt LiDAR lần lượt để lấy mẫu dữ liệu). 
