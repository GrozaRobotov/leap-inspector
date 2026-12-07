# Установка симулятора (критерий 1)

Проект проверяется в штатной среде **Клевер 5** (`clover2`, ROS 2 Jazzy,
Gazebo Sim). Используйте готовый образ виртуальной машины или Dev Container —
это и есть выполнение пункта 1 «Установка образа симулятора Gazebo».

Официальная инструкция: <https://clover2.klever-doc.tech/ru/Simulator/Installation.html>

---

## Вариант A. Образ VMware / UTM (рекомендуется)

1. Скачайте образ для своей платформы по ссылке из документации
   (`Simulator → Installation → VMware Workstation` или `UTM`).
2. Импортируйте образ в VMware Workstation (Windows/Linux) или UTM (macOS
   Apple Silicon).
3. Запустите виртуальную машину и войдите в систему. Рабочая директория
   проекта — `~/clover2-dev`; учётные данные и параметры сети указаны в
   документации образа.
4. Проверьте, что штатный симулятор запускается:

   ```bash
   cd ~/clover2-dev
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch clover2_sim gz_simple.launch.py
   ```

   Должно открыться окно Gazebo с квадрокоптером. Закройте его (`Ctrl+C`),
   прежде чем запускать мир ЛЭП.

5. Если образ обновлялся или пакеты не собраны:

   ```bash
   cd ~/clover2-dev
   colcon build --symlink-install
   source install/setup.bash
   ```

## Вариант B. Dev Container

1. Установите Docker и VS Code с расширением **Dev Containers**.
2. Откройте папку `~/clover2-dev` (или клон `clover2`) в VS Code.
3. Выполните **Dev Containers: Reopen in Container** и дождитесь сборки
   контейнера.
4. В терминале контейнера проверьте запуск:

   ```bash
   cd ~/clover2-dev
   source install/setup.bash
   ros2 launch clover2_sim gz_simple.launch.py
   ```

> В Dev Container по умолчанию используется рендер `ogre2`. Если картинка
> не отображается, переключитесь на `ogre`:
> `export CLOVER2_GZ_SIM_RENDER_ENGINE=ogre`.

---

## После установки образа

Клонируйте проект в `src` workspace и выполните настройку:

```bash
cd ~/clover2-dev/src
git clone https://github.com/<ваш-аккаунт>/leap-inspector.git
cd leap-inspector
./scripts/setup.sh
```

Затем:

```bash
./scripts/run_sim.sh     # мир clover2_aruco, PX4, две камеры, карта ArUco
./scripts/run_web.sh     # http://localhost:8000
```

---

## Что показать проверяющему по пункту 1

- Загрузку образа (окно VMware/UTM или Dev Container).
- Успешный запуск `ros2 launch leap_inspector sim.launch.py` (или
  `./scripts/run_sim.sh`) с окном Gazebo.
- Отсутствие ошибок в терминале запуска.

Этого достаточно: образ установлен, симулятор работает, проект в нём
воспроизводится.
