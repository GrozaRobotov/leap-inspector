# Результат обследования одного изолятора.
# Координаты x, y — центр основания опоры в системе aruco_map (метры).
# Пара (tower_id, number) однозначно определяет изолятор: повторное
# наблюдение обновляет запись, а не создаёт новый объект.
string tower_id
float64 x
float64 y
uint8 number
string color
string state
float32 confidence
