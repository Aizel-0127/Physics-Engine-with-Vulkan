#include "Config.h"
#include "MainWindow.h"
#include "Physics/PhysicsMath.h"
#include "Physics/Joints/RevoluteJoint.h"
#include "Physics/Joints/DistanceJoint.h"
#include "Physics/PolygonShape.h"
#include "Physics/CircleShape.h"


void MainApp::mainLoop()
{
    // 1. Запускаем поток рендеринга перед началом основного цикла
    isRunning = true;
    renderThread = std::thread(&MainApp::renderLoop, this);

    // 2. Основной цикл теперь отвечает ТОЛЬКО за события окна
    while (!glfwWindowShouldClose(window))
    {
        glfwPollEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        // Здесь мы можем добавить sleep, чтобы основной поток не жрал 100% CPU,
        // если окно просто висит на фоне. Но для начала можно и так.
    }

    // 3. Когда окно закрывается, сообщаем потоку рендеринга остановиться
    isRunning = false;

    // 4. Ждем, пока поток рендеринга завершит свою работу
    if (renderThread.joinable()) {
        renderThread.join();
    }

    // 5. vkDeviceWaitIdle(device); - уже сделано в MainApp::run()
    
}

// Новая функция, которая выполняется в отдельном потоке
void MainApp::renderLoop()
{
    auto lastTime = std::chrono::high_resolution_clock::now();
    while (isRunning)
    {
        WindowRect now = readWindowRect(hwnd);
        auto currentTime = std::chrono::high_resolution_clock::now();
        float deltaTime = std::chrono::duration<float>(currentTime - lastTime).count();
        if (debugSettings.targetFPS != 0)
        {
            // 1. Вычисляем, сколько времени ДОЛЖЕН длиться один кадр (в секундах)
            float targetFrameTime = 1.0f / static_cast<float>(debugSettings.targetFPS);

            // 2. Если предыдущий кадр отрисовался быстрее, чем нужно, — спим
            if (deltaTime < targetFrameTime)
            {
                // Вычисляем, сколько миллисекунд не хватает до идеала
                auto timeToSleep = std::chrono::duration<float>(targetFrameTime - deltaTime);

                // Спим
                std::this_thread::sleep_for(timeToSleep);

                // 3. КРИТИЧЕСКИ ВАЖНО: обновляем время после сна!
                // Иначе физика будет думать, что кадр занял 0.001 сек, и симуляция замедлится.
                currentTime = std::chrono::high_resolution_clock::now();
                deltaTime = std::chrono::duration<float>(currentTime - lastTime).count();
            }
        }
        lastTime = currentTime;
        //RECT rect;
        //if (GetClientRect(hwnd, &rect)) // Получаем актуальный размер клиентской области
        //{
        //    int width = rect.right - rect.left;
        //    int height = rect.bottom - rect.top;

        //    // Если размер изменился по сравнению с текущим swapchain
        //    if (width > 0 && height > 0 && (width != swapchain.currentWidth || height != swapchain.currentHeight))
        //    {
        //        swapchain.currentWidth = width;
        //        swapchain.currentHeight = height;
        //        swapchain.framebufferResized = true; // Сигнализируем о необходимости пересоздать swapchain
        //    }
        //}

       
        // 1. Обновляем физику
        physicsWorld.update(deltaTime, debugSettings.timeScale);
        cleanupOutOfBounds();
        // 2. Синхронизируем визуальные объекты с физическими
        const auto& bodies = physicsWorld.getBodies();

        // --- Синхронизация КРУГОВ (просто перенос позиции) ---
        for (auto& circle : scene.circles) {
            if (circle.physicsIndex != UINT32_MAX && circle.physicsIndex < bodies.size()) {
                const auto& body = bodies[circle.physicsIndex];
                circle.center = { body.transform.p.x, body.transform.p.y};
            }
        }
        
        if (now.isValid())
        {

            if (!prevWindow.isValid())
                prevWindow = now;
            int dLeft = now.x - prevWindow.x;
            int dRight = (now.x + now.w) - (prevWindow.x + prevWindow.w);
            int dTop = now.y - prevWindow.y;
            int dBottom = (now.y + now.h) - (prevWindow.y + prevWindow.h);

            WorldBounds old_wb = physicsWorld.worldBounds;
            physicsWorld.worldBounds.x_min += dLeft / phys::PIXELS_PER_METER;
            physicsWorld.worldBounds.x_max += dRight / phys::PIXELS_PER_METER;
            physicsWorld.worldBounds.y_min += dTop / phys::PIXELS_PER_METER;
            physicsWorld.worldBounds.y_max += dBottom / phys::PIXELS_PER_METER;

            updateWalls(old_wb, physicsWorld.worldBounds, deltaTime);
            prevWindow = now;
            renderer.drawFrame(context, swapchain, pipelines, resources, scene, physicsWorld, debugSettings, tracyVkCtx);
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        FrameMark;
    }
}

void MainApp::initWindow()
{
    if (!glfwInit())
        throw std::runtime_error("Failed to initialize GLFW");
    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API); //Not using OpenGL

    window = glfwCreateWindow(WIDTH, HEIGHT, "DaGame", nullptr, nullptr);
    if (!window) {
        throw std::runtime_error("Failed to create GLFW window");
    }

    // Получаем HWND и сохраняем в поле класса
    hwnd = glfwGetWin32Window(window);

    glfwSetWindowUserPointer(window, this);
    //glfwSetFramebufferSizeCallback(window, framebufferResizeCallback);
}

void MainApp::framebufferResizeCallback(GLFWwindow* window, int width, int height) {
    auto app = reinterpret_cast<MainApp*>(glfwGetWindowUserPointer(window));
    app->swapchain.currentWidth = width;
    app->swapchain.currentHeight = height;
    app->swapchain.framebufferResized = true;
}



void MainApp::initScene() {
    // =========================================================
    // 1. Создаем стены (Статические объекты)
    // =========================================================
    float wallThickness = 50.0f;
    glm::vec4 wallColor = { 0.3f, 0.3f, 0.3f, 1.0f };

    //// Пол (нижняя стена)
    scene.addStaticQuad(physicsWorld,
        { WIDTH / 2.0f, HEIGHT + wallThickness / 2.0f },
        { WIDTH / 2.0f, wallThickness / 2.0f },
        wallColor);

    // Потолок (верхняя стена)
    scene.addStaticQuad(physicsWorld,
        { WIDTH / 2.0f, -wallThickness / 2.0f },
        { WIDTH / 2.0f, wallThickness / 2.0f },
        wallColor);

    // Левая стена
    scene.addStaticQuad(physicsWorld,
        { -wallThickness / 2.0f, HEIGHT / 2.0f },
        { wallThickness / 2.0f, HEIGHT / 2.0f },
        wallColor);

    // Правая стена
    scene.addStaticQuad(physicsWorld,
        { WIDTH + wallThickness / 2.0f, HEIGHT / 2.0f },
        { wallThickness / 2.0f, HEIGHT / 2.0f },
        wallColor);

    // =========================================================
    // 2. Создаем тестовые круги (Динамические объекты)
    // =========================================================
    //scene.addPhysicalCircle(physicsWorld,
    //    { WIDTH / 2.0f, HEIGHT / 2.0f }, 100.0f,
    //    { 1.0f, 0.5f, 0.0f, 1.0f }, 10.0f);

    //scene.addPhysicalCircle(physicsWorld,
    //    { WIDTH / 4.0f, HEIGHT / 4.0f }, 50.0f,
    //    { 0.0f, 0.5f, 0.7f, 1.0f }, 2.0f);

    //scene.addPhysicalCircle(physicsWorld,
    //    { WIDTH * 3.0f / 4.0f, HEIGHT / 4.0f }, 30.0f,
    //    { 0.2f, 0.2f, 0.8f, 1.0f }, 1.0f);

    //// =========================================================
    //// 3. Создаем произвольный выпуклый четырёхугольник (Трапеция)
    //// =========================================================
    //std::vector<glm::vec2> trapezoidVerts = {
    //    glm::vec2(-60.0f,  30.0f),
    //    glm::vec2(60.0f,  30.0f),
    //    glm::vec2(30.0f, -30.0f),
    //    glm::vec2(-30.0f, -30.0f)
    //};

    //scene.addPhysicalPolygon(physicsWorld,
    //    { WIDTH / 2.0f, HEIGHT / 3.0f },
    //    trapezoidVerts,
    //    { 0.2f, 0.8f, 0.2f, 1.0f },
    //    1.0f
    //);
    std::vector<glm::vec2> newVerts = {
        glm::vec2(-60.0f,  30.0f),
        glm::vec2(30.0f,  30.0f),
        glm::vec2(60.0f, -30.0f),
        glm::vec2(-30.0f, -30.0f)
    };
    phys::Rot newRot(phys::pi / 3);
    scene.addPhysicalPolygon(physicsWorld,
        { 400.0f, 200.0f },
        newVerts,
        { 0.2f, 0.8f, 0.2f, 1.0f },
        1.0f
    );
    for (int i = 0; i < newVerts.size(); i++)
        newVerts[i] = { newRot.c * newVerts[i].x - newRot.s * newVerts[i].y, newRot.s * newVerts[i].x + newRot.c * newVerts[i].y };
    scene.addPhysicalPolygon(physicsWorld,
        { 200.0f, 300.0f },
        newVerts,
        { 0.2f, 0.8f, 0.2f, 1.0f },
        1.0f
    );
    // Создаем два тела (например, квадрат и землю)
    // Предположим, вы сохранили их индексы:
    size_t bodyAIdx = scene.polygons[scene.polygons.size()-2].physicsIndex;
    size_t bodyBIdx = scene.polygons[scene.polygons.size() - 1].physicsIndex;

    // 1. Создаем определение джойнта
    phys::RevoluteJointDef revoluteDef;

    // 2. Передаем указатели на тела
    // ВНИМАНИЕ: Если вы используете vector, убедитесь, что capacity хватает!
    revoluteDef.bodyA = bodyAIdx;
    revoluteDef.bodyB = bodyBIdx;

    // 3. Задаем якорь (точку вращения) в мировых координатах
    phys::Vec2 worldAnchor(300.0f, 250.0f);
    revoluteDef.Initialize(physicsWorld.getBodiesNotConst(), revoluteDef.bodyA, revoluteDef.bodyB, worldAnchor);

    // 4. (Опционально) Настраиваем мотор или лимиты
    revoluteDef.enableMotor = true;
    revoluteDef.motorSpeed = 5.0f; // рад/сек
    revoluteDef.maxMotorTorque = 100.0f;

    // 5. Добавляем в мир
    physicsWorld.addJoint(&revoluteDef);
}

void MainApp::initTestSceneJoints() {
    physicsWorld.worldBounds.x_max = WIDTH / phys::PIXELS_PER_METER;
    physicsWorld.worldBounds.y_max = HEIGHT / phys::PIXELS_PER_METER;
    // 1. Базовые стены
    float wallThickness = 1.0f;
    glm::vec4 wallColor = { 0.3f, 0.3f, 0.3f, 1.0f };
    scene.addStaticQuad(physicsWorld, { physicsWorld.worldBounds.x_max / 2, physicsWorld.worldBounds.y_max + wallThickness / 2.0f }, { physicsWorld.worldBounds.x_max / 2.0f, wallThickness / 2.0f }, wallColor);
    scene.addStaticQuad(physicsWorld, { physicsWorld.worldBounds.x_max / 2.0f, -wallThickness / 2.0f }, { physicsWorld.worldBounds.x_max / 2.0f, wallThickness / 2.0f }, wallColor);
    scene.addStaticQuad(physicsWorld, { -wallThickness / 2.0f, physicsWorld.worldBounds.y_max / 2.0f }, { wallThickness / 2.0f, physicsWorld.worldBounds.y_max / 2.0f }, wallColor);
    scene.addStaticQuad(physicsWorld, { physicsWorld.worldBounds.x_max + wallThickness / 2.0f, physicsWorld.worldBounds.y_max / 2.0f }, { wallThickness / 2.0f, physicsWorld.worldBounds.y_max / 2.0f }, wallColor);

    // "Крыша" (потолок для креплений)
    scene.addStaticQuad(physicsWorld, { physicsWorld.worldBounds.x_max / 2.0f, 1.0f }, { physicsWorld.worldBounds.x_max / 2.0f, 0.20f }, { 0.4f, 0.4f, 0.4f, 1.0f });
    
    size_t ceilingIdx = scene.polygons.back().physicsIndex;
    physicsWorld.getBodiesNotConst()[ceilingIdx].friction = 0;
    physicsWorld.getBodiesNotConst()[ceilingIdx].restitution = 1;
    float pivotY = physicsWorld.worldBounds.y_min + 1.20f; // Низ потолка. К этой точке будем крепить маятники.
    float armHeight = 2.50f;

    // Вспомогательная лямбда для создания рычага
    auto createArm = [&](float x, float angle, glm::vec4 color) {
        std::vector<glm::vec2> verts = {
            { -0.20f, -armHeight / 2.0f },{ 0.20f, -armHeight / 2.0f },
            { 0.20f,  armHeight / 2.0f },{ -0.20f,  armHeight / 2.0f }
        };

        // Поворачиваем вершины для начального наклона
        phys::Rot rot(angle);
        for (auto& v : verts) {
            v = { rot.c * v.x - rot.s * v.y, rot.s * v.x + rot.c * v.y };
        }

        // Позиция центра масс (отступаем от потолка ровно на половину длины рычага)
        // Если угол не 0, центр сместится по X, но мы просто зададим позицию так, чтобы верхушка была у потолка.
        phys::Vec2 topOffset = { rot.s * (armHeight / 2.0f), -rot.c * (armHeight / 2.0f) };
        glm::vec2 centerPos = { x + topOffset.x, pivotY - topOffset.y};

        scene.addPhysicalPolygon(physicsWorld, centerPos, verts, color, 5.0f);
        size_t bodyIdx = scene.polygons.back().physicsIndex;

        // ОТКЛЮЧАЕМ ДЕМПФИРОВАНИЕ (чтобы маятники качались вечно)
        physicsWorld.getBodiesNotConst()[bodyIdx].angularDamping = 0.0f;

        return bodyIdx;
        };

    // =========================================================
    // 1. Классический маятник (Свободное вращение)
    // =========================================================
    //{
    //    float x = WIDTH * 0.15f;
    //    // Создаем рычаг сразу под углом 45 градусов, чтобы он начал падать
    //    size_t bodyIdx = createArm(x, phys::pi / 4.0f, { 0.8f, 0.2f, 0.2f, 1.0f });

    //    phys::RevoluteJointDef def;
    //    def.bodyA = ceilingIdx;
    //    def.bodyB = bodyIdx;
    //    def.Initialize(physicsWorld.getBodiesNotConst(), def.bodyA, def.bodyB, phys::Vec2(x, pivotY));
    //    physicsWorld.addJoint(&def);
    //}

    // =========================================================
    // 2. Мотор (Маятник крутится сам)
    // =========================================================
    {
        float x = physicsWorld.worldBounds.x_min + physicsWorld.worldBounds.Width() * 0.38f;
        size_t bodyIdx = createArm(x, 0.0f, { 0.2f, 0.8f, 0.2f, 1.0f }); // Изначально вертикально

        phys::RevoluteJointDef def;
        def.bodyA = ceilingIdx;
        def.bodyB = bodyIdx;
        def.Initialize(physicsWorld.getBodiesNotConst(), def.bodyA, def.bodyB, phys::Vec2(x, pivotY));

        def.enableMotor = true;
        def.motorSpeed = 3.0f;           // Скорость 3 радиана/сек
        def.maxMotorTorque = 100000.0f;  // ОГРОМНЫЙ момент, чтобы точно провернуть

        physicsWorld.addJoint(&def);
    }

    //// =========================================================
    //// 3. Ограничение угла (Маятник с амплитудой +/- 30 градусов)
    //// =========================================================
    //{
    //    float x = WIDTH * 0.62f;
    //    // Создаем рычаг под углом 45 градусов, чтобы он сразу полетел в сторону лимита
    //    size_t bodyIdx = createArm(x, phys::pi / 4.0f, { 0.8f, 0.8f, 0.2f, 1.0f });

    //    phys::RevoluteJointDef def;
    //    def.bodyA = ceilingIdx;
    //    def.bodyB = bodyIdx;
    //    def.Initialize(physicsWorld.getBodiesNotConst(), def.bodyA, def.bodyB, phys::Vec2(x, pivotY));

    //    def.enableLimit = true;
    //    def.lowerAngle = -phys::pi / 6.0f; // -30 градусов
    //    def.upperAngle = phys::pi / 6.0f; // +30 градусов

    //    physicsWorld.addJoint(&def);
    //}

    // =========================================================
    // 4. Пружинный маятник (DistanceJoint)
    // =========================================================
    {
        float x = physicsWorld.worldBounds.x_min + physicsWorld.worldBounds.Width() * 0.85f;

        // Тяжелый шар
        scene.addPhysicalCircle(physicsWorld, { x, 3.50f }, 0.40f, { 0.2f, 0.5f, 0.8f, 1.0f }, 20.0f);
        size_t bodyIdx = scene.circles.back().physicsIndex;

        phys::DistanceJointDef def;
        def.bodyA = ceilingIdx;
        def.bodyB = bodyIdx;
        // Длина веревки: от потолка (120) до центра шара (350) = 230
        def.Initialize(physicsWorld.getBodiesNotConst(), def.bodyA, def.bodyB, phys::Vec2(x, pivotY), phys::Vec2(x, 3.50f));

        def.frequencyHz = 0.8f;   // Более высокая частота = энергичные пружины
        def.dampingRatio = 0.0f;  // 0.0 = нет затухания, качается вечно
        //def.k = 1000.0f;

        physicsWorld.addJoint(&def);
    }
}


int main() {
    MainApp app;

    try {
        app.run();
    }
    catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}

WindowRect readWindowRect(HWND hwnd)
{
    RECT rect;
    GetClientRect(hwnd, &rect); // Получаем актуальный размер клиентской области

    // Инициализируем точку левым верхним углом клиентской области (0, 0)
    POINT p = { 0, 0 };

    // Передаем адрес переменной p
    ClientToScreen(hwnd, &p); // Получаем координаты клиентской области на экране

    WindowRect resRect;
    resRect.h = rect.bottom - rect.top;
    resRect.w = rect.right - rect.left;

    // Теперь p - это обычная структура, поэтому используем точку (.), а не стрелку (->)
    resRect.x = p.x;
    resRect.y = p.y;

    return resRect;
}

glm::mat4 computeProjection(const WorldBounds& wb, const Camera& cam)
{
    phys::Vec2 c = wb.Center();
    float halfW = (wb.x_max - wb.x_min) * 0.5f / cam.zoom;
    float halfH = (wb.y_max - wb.y_min) * 0.5f / cam.zoom;
    return glm::ortho(c.x - halfW, c.x + halfW,
        c.y - halfH, c.y + halfH, -1.0f, 1.0f);
}

void MainApp::updateWalls(const WorldBounds& old_wb, const WorldBounds& new_wb, float dt) {
    // Если размеры не изменились, ничего не делаем (оптимизация)
    if (old_wb.Width() == new_wb.Width() && old_wb.Height() == new_wb.Height() &&
        old_wb.x_min == new_wb.x_min && old_wb.y_min == new_wb.y_min) {
        for (auto& body : physicsWorld.getBodiesNotConst()) {
            if (body.type == BodyType::Static) {
                body.velocity = { 0.0f,0.0f };
            }
        }
        return;
    }

    float scaleX = new_wb.Width() / old_wb.Width();
    float scaleY = new_wb.Height() / old_wb.Height();

    if (std::abs(scaleX - 1.0f) > FLOAT_EPS && std::abs(scaleY - 1.0f) > FLOAT_EPS) {
        physicsWorld.clearPersistentContacts();
    }

    auto& bodies = physicsWorld.getBodiesNotConst();
    // Проходим по всем полигонам сцены, чтобы найти статические тела
    for (auto& poly : scene.polygons) {
        if (poly.physicsIndex == UINT32_MAX) continue;

        Rigidbody2D& body = bodies[poly.physicsIndex];
        if (body.type != BodyType::Static) continue;

        // 1. Обновляем позицию (переводим в относительные координаты и обратно)
        float tx = (body.transform.p.x - old_wb.x_min) / old_wb.Width();
        float ty = (body.transform.p.y - old_wb.y_min) / old_wb.Height();

        phys::Vec2 new_p = {
            new_wb.x_min + tx * new_wb.Width(),
            new_wb.y_min + ty * new_wb.Height()
        };

        // Задаем скорость для физики (чтобы мячи отскакивали от движущихся стен)
        if (dt > 0.0f) {
            body.velocity = (new_p - body.transform.p);
            body.velocity.x /= dt;
            body.velocity.y /= dt;
            float speedSq = body.velocity.LengthSquared();
            if (speedSq > maxWallSpeed * maxWallSpeed) {
                body.velocity *= maxWallSpeed / std::sqrt(speedSq);
            }
        }
        else {
            body.velocity = { 0.0f, 0.0f };
        }
        body.transform.p = new_p;
        body.angularVelocity = 0.0f;

        // 2. Обновляем визуальные локальные вершины
        for (int i = 0; i < poly.vertexCount; ++i) {
            poly.points[i].x *= scaleX;
            poly.points[i].y *= scaleY;
        }

        // 3. Обновляем физическую форму (цикл по всем формам тела)
        for (auto& shapePtr : body.shapes) {
            if (shapePtr->GetType() == phys::Shape::e_polygon) {
                phys::PolygonShape* shape = static_cast<phys::PolygonShape*>(shapePtr.get());

                phys::Vec2 newVerts[8];
                for (int i = 0; i < shape->m_count; ++i) {
                    newVerts[i].x = shape->m_vertices[i].x * scaleX;
                    newVerts[i].y = shape->m_vertices[i].y * scaleY;
                }
                // Пересоздаем полигон (Set пересчитает нормали и центроид)
                shape->Set(newVerts, shape->m_count);
            }
            else if (shapePtr->GetType() == phys::Shape::e_circle) {
                phys::CircleShape* shape = static_cast<phys::CircleShape*>(shapePtr.get());
                // Масштабируем радиус и смещение центра круга
                shape->m_radius *= (scaleX + scaleY) / 2; // (или (scaleX+scaleY)/2 для равномерного масштаба)
                shape->m_p.x *= scaleX;
                shape->m_p.y *= scaleY;
            }
        }

        // После изменения всех форм НУЖНО пересчитать общий центр масс и инерцию тела!
        float mass = body.mass;
        float inertia = body.inertia;
        body.ComputeMass(1.0f);
        body.setMass(mass);
        body.setInertia(inertia);
    }
}

void MainApp::cleanupOutOfBounds() {
    std::vector<size_t> toRemove;
    const auto& bodies = physicsWorld.getBodies();
    const auto& wb = physicsWorld.worldBounds;
    float margin = 20.0f; // На сколько метров можно вылететь за экран перед удалением

    // 1. Ищем, кого нужно удалить
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (bodies[i].type != BodyType::Dynamic) continue;

        phys::Vec2 p = bodies[i].transform.p;
        if (p.x < wb.x_min - margin || p.x > wb.x_max + margin ||
            p.y < wb.y_min - margin || p.y > wb.y_max + margin) {
            toRemove.push_back(i);
        }
    }

    if (toRemove.empty()) return;

    // 2. Удаляем из физики и получаем карту индексов
    std::vector<uint32_t> oldToNew = physicsWorld.removeBodies(toRemove);

    // 3. Обновляем картинку
    scene.updateSceneIndices(oldToNew);
}