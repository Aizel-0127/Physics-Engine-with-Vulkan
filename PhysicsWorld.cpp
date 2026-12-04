//#include "Physics/Rigidbody2D.h"
#include "PhysicsWorld.h"
#include "Physics/CircleShape.h"
#include "Physics/PolygonShape.h"
#include "Physics/ChainShape.h"
#include "Physics/EdgeShape.h"
#include "Physics/Joints/DistanceJoint.h"

#include <vector>

void PhysicsWorld::clearBodies()
{
    for (int i = bodies.size()-1; i >= 0; i--) {
        if (!bodies[i].shapes.empty() && bodies[i].invMass != 0) {
            bodies.erase(bodies.begin() + i);
        }
    }
    validateJoints();
}



void PhysicsWorld::update(float realDeltaTime, float timeScale) {
    // Защита от огромных dt (например, если вкладка была свернута)
    if (realDeltaTime > MAX_FRAME_TIME) realDeltaTime = MAX_FRAME_TIME;

    accumulator += realDeltaTime;

    // Выполняем фиксированные шаги
    while (accumulator >= FIXED_TIMESTEP) {
        step(FIXED_TIMESTEP * timeScale);
        accumulator -= FIXED_TIMESTEP;
    }
}

PhysicsWorld::~PhysicsWorld() {
}

void PhysicsWorld::step(float dt) {
    // 1. Сбрасываем аккумулятор сил
    for (auto& body : bodies) {
        body.forceAccumulator.SetZero();
        body.torque = 0.0f;
    }
    //std::cout << "Check 1: " << getTotalEnergy()<<std::endl;
    // 2. Собираем силы (гравитация)
    applyGravity();
   
    //std::cout << "Check 2: " << getTotalEnergy() << std::endl;
    // 3. Применяем силы пружин
    /*for (phys::Joint* joint : joints) {
        if (joint->GetType() == phys::e_distanceJoint) {
            static_cast<phys::DistanceJoint*>(joint)->ApplySpringForces(bodies);
        }
    }*/
    for (auto& body : bodies) {
        if (body.type != BodyType::Dynamic) continue;
        phys::Vec2 a = body.forceAccumulator * body.invMass;
        float angularAcceleration = body.invInertia * body.torque;
        body.velocity += (0.5f * dt) * a;
        body.transform.p += dt * body.velocity; // Обновляем позицию
        // 4. Velocity Verlet для угловой скорости
        body.angularVelocity += 0.5f * dt * angularAcceleration;
        body.transform.q.Set(body.transform.q.GetAngle() + body.angularVelocity * dt);
        
    }
    // 3. Пересчитываем силы на НОВОЙ позиции!
    for (auto& body : bodies) {
        body.forceAccumulator.SetZero();
        // ...
    }
    applyGravity();
    // 3. Применяем силы пружин
    for (int i = 0; i < joints.size();i++) {
        if (joints[i]->GetType() == phys::e_distanceJoint) {
            static_cast<phys::DistanceJoint*>(joints[i].get())->ApplySpringForces(bodies);
        }
    }


    // 4. Вторая половина шага Верле: обновляем скорость
    for (auto& body : bodies) {
        if (body.type != BodyType::Dynamic) continue;
        phys::Vec2 a = body.forceAccumulator * body.invMass;
        float angularAcceleration = body.invInertia * body.torque;
        body.velocity += (0.5f * dt) * a; // Добавляем оставшуюся половину
        body.angularVelocity += 0.5f * dt * angularAcceleration;

        // 5. Применяем угловое демпфирование (как в Box2D)
        // Ограничиваем множитель, чтобы он не стал отрицательным
        float dampingFactor = std::max(0.0f, 1.0f - dt * body.angularDamping);
        body.angularVelocity *= dampingFactor;
    }
    //std::cout << "Check 3: " << getTotalEnergy() << std::endl;

    // phys::DistanceJoint* distJoint = static_cast<phys::DistanceJoint*>(joints[0]);
    //std::cout << distJoint->GetRestLength(bodies) << "\t"<< distJoint->GetLength()<<std::endl;
    // 3. Вычисляем радиус-векторы от центра масс до якорей
    //std::cout<<bodies[5].transform.p.y<<"\t"<< (bodies[5].forceAccumulator - gravitySettings.downwardDirection * (gravitySettings.downwardStrength * bodies[5].mass)).y << "\t" << "k = " <<
    //    (bodies[5].forceAccumulator - gravitySettings.downwardDirection * (gravitySettings.downwardStrength * bodies[5].mass)).y/ (distJoint->GetRestLength(bodies) - distJoint->GetLength())<<std::endl;
    // 3. Интегрируем (Verlet + Sleeping)
    //integrate(dt);
    //std::cout << "Check 4: " << getTotalEnergy() << std::endl;
    // 2. Поиск столкновений
    
    for (int i = 0; i < joints.size(); i++) {
        if (joints[i]->IsActive()) {

            joints[i]->InitVelocityConstraints(getBodiesNotConst(), dt, 1.0f, true);
        }
    }
    //std::cout << "Check 5: " << getTotalEnergy() << std::endl;
    std::vector<ContactConstraint> contacts;
    findCollisions(contacts);
    // 3. Перенос импульсов с прошлого кадра (Warm Starting)
    matchAndTransferImpulses(contacts);
    // 4. Инициализация джойнтов (вычисление масс и прогрев)
    //std::cout << "Check 6: " << getTotalEnergy() << std::endl;

    // 4. Применение старых импульсов к скоростям
    for (auto& cc : contacts) {
        warmStartContact(cc);
    }

    // 4. Решатель скоростей (Velocity Solver)
    // 8 итераций достаточно для стабильной стопки из 100 объектов
    for (int iter = 0; iter < MAX_ITER_VELOCITY_SOLVER; ++iter) {
        // Решаем контакты
        for (auto& cc : contacts) {
            solveContactVelocity(cc);
        }
        // Решаем джойнты
        for (int i = 0; i < joints.size(); i++) {
            if (joints[i]->IsActive()) {
                joints[i]->SolveVelocityConstraints(getBodiesNotConst());
            }
        }
    }
    //std::cout << "Check 7: " << getTotalEnergy() << std::endl;
    for (int iter = 0; iter < MAX_ITER_POSITION_SOLVER; ++iter) {
        bool contactsResolved = true;
        for (auto& cc : contacts) {
            if (!solveContactPosition(cc)) contactsResolved = false;
        }

        bool jointsResolved = true;
        for (int i = 0; i < joints.size(); i++) {
            if (joints[i]->IsActive()) {
                if (!joints[i]->SolvePositionConstraints(getBodiesNotConst()))
                    jointsResolved = false;
            }
        }

        if (contactsResolved && jointsResolved) break;
    }
    //std::cout << "Check 8: " << getTotalEnergy() << std::endl;
    // 6. Сохраняем контакты для следующего кадра
    m_persistentContacts = contacts;
    // 7. Логика сна
    for (auto& body : bodies) {
        if (body.type != BodyType::Dynamic || body.isSleeping) continue;

        // Вычисляем квадрат скорости (для производительности)
        float linVelSq = phys::Dot(body.velocity, body.velocity);
        float angVelSq = body.angularVelocity * body.angularVelocity;

        // Если объект движется медленнее порога
        if (linVelSq < phys::linearSleepTolerance * phys::linearSleepTolerance &&
            angVelSq < phys::angularSleepTolerance * phys::angularSleepTolerance)
        {
            body.sleepTimer += dt;

            // Если он лежит неподвижно достаточно долго (например, 0.5 сек) — усыпляем
            if (body.sleepTimer > phys::timeToSleep) {
                body.isSleeping = true;
                body.velocity.SetZero();        // Обнуляем скорости
                body.angularVelocity = 0.0f;
            }
        }
        else {
            // Если объект двигается, сбрасываем таймер
            body.sleepTimer = 0.0f;
        }
    }
   clampVelocities();  //Ограничение линейных и угловых скоростей величинами MAX_LINEAR_VELOCITY и MAX_ANGULAR_VELOCITY
}

// Вспомогательная функция для получения конкретного ребра из ChainShape
static void GetEdgeFromShape(const phys::Shape* shape, int childIndex,
    phys::EdgeShape& edgeOut,
    const phys::Transform& xf,
    phys::Transform& edgeTransform)
{
    if (shape->GetType() == phys::Shape::e_chain) {
        const phys::ChainShape* chain = static_cast<const phys::ChainShape*>(shape);
        chain->GetChildEdge(&edgeOut, childIndex);
        // Трансформация для цепочки — это трансформация самого тела
        edgeTransform = xf;
    }
    else {
        const phys::EdgeShape* edge = static_cast<const phys::EdgeShape*>(shape);
        edgeOut = *edge;
        edgeTransform = xf;
    }
}

void PhysicsWorld::applyGravity() {
    // --- 1. Нисходящая гравитация ---
    if (gravitySettings.enableDownward) {
        for (auto& body : bodies) {
            if (body.type != BodyType::Dynamic || body.isSleeping) continue;

            // F = m * g (сила = масса * ускорение свободного падения)
            phys::Vec2 gravityForce = gravitySettings.downwardDirection *
                (gravitySettings.downwardStrength * body.mass);

            body.forceAccumulator += gravityForce;
        }
    }

    // --- 2. Взаимная гравитация ---
    if (gravitySettings.enableMutual) {
        for (size_t i = 0; i < bodies.size(); ++i) {
            // Статические и спящие тела не притягиваются
            if (bodies[i].type != BodyType::Dynamic || bodies[i].isSleeping) continue;

            for (size_t j = i + 1; j < bodies.size(); ++j) {
                if (bodies[j].type == BodyType::Kinematic || bodies[j].isSleeping) continue;

                // Вектор от i к j
                phys::Vec2 delta = bodies[j].transform.p - bodies[i].transform.p;
                float distSq = phys::Dot(delta, delta);
                float dist = std::sqrt(distSq);

                if (dist > 0.0001f) {
                    // Направление силы (нормализованный вектор)
                    phys::Vec2 dir = (1.0f / dist) * delta;

                    // Смягчение (чтобы избежать бесконечной силы при dist -> 0)
                    float softDistSq = distSq + (gravitySettings.mutualSoftening * gravitySettings.mutualSoftening);

                    // F = G * m1 * m2 / r^2
                    float forceMagnitude = gravitySettings.gravitationalConstant *
                        bodies[i].mass * bodies[j].mass / softDistSq;

                    phys::Vec2 force = forceMagnitude * dir;

                    // Применяем силу к обоим телам (в противоположных направлениях)
                    bodies[i].forceAccumulator += force;
                    bodies[j].forceAccumulator -= force;
                }
            }
        }
    }
}

void PhysicsWorld::integrate(float dt) {
    for (auto& body : bodies) {
        if (body.type != BodyType::Dynamic || body.isSleeping) continue;

        // 1. Вычисляем линейное ускорение
        phys::Vec2 linearAcceleration = body.invMass * body.forceAccumulator;

        // 2. Вычисляем угловое ускорение (alpha = torque / I)
        float angularAcceleration = body.invInertia * body.torque;

        // 3. Velocity Verlet для линейной скорости
        //body.velocity += (0.5f * dt) * linearAcceleration;
        //body.transform.p += dt * body.velocity;
        //body.velocity += (0.5f * dt) * linearAcceleration;
        body.velocity += linearAcceleration * dt;
        body.transform.p += body.velocity * dt;

        // 4. Velocity Verlet для угловой скорости
        body.angularVelocity += 0.5f * dt * angularAcceleration;
        body.transform.q.Set(body.transform.q.GetAngle() + body.angularVelocity * dt);
        body.angularVelocity += 0.5f * dt * angularAcceleration;

        // 5. Применяем угловое демпфирование (как в Box2D)
        // Ограничиваем множитель, чтобы он не стал отрицательным
        float dampingFactor = std::max(0.0f, 1.0f - dt * body.angularDamping);
        body.angularVelocity *= dampingFactor;

        // 6. Логика сна
        if (phys::Dot(body.velocity, body.velocity) < 25.0f) {
            body.sleepTimer += dt;
            if (body.sleepTimer > 0.5f) {
                body.isSleeping = true;
                body.velocity.SetZero();
                body.angularVelocity = 0.0f;
            }
        }
        else {
            body.sleepTimer = 0.0f;
        }
    }
}



void PhysicsWorld::warmStartContact(ContactConstraint& cc) {
    Rigidbody2D* a = cc.bodyA;
    Rigidbody2D* b = cc.bodyB;

    for (int i = 0; i < cc.manifold.pointCount; ++i) {
        auto& cp = cc.points[i];
        phys::Vec2 P = cp.normalImpulse * cc.normal + cp.tangentImpulse * phys::Cross(cc.normal, 1.0f);

        // Применяем накопленные импульсы к телам
        a->velocity -= a->invMass * P;
        a->angularVelocity -= a->invInertia * phys::Cross(cp.rA, P);

        b->velocity += b->invMass * P;
        b->angularVelocity += b->invInertia * phys::Cross(cp.rB, P);
    }
}

void PhysicsWorld::solveContactVelocity(ContactConstraint& cc) {
    Rigidbody2D* a = cc.bodyA;
    Rigidbody2D* b = cc.bodyB;
    phys::Vec2 tangent = phys::Cross(cc.normal, 1.0f);

    for (int i = 0; i < cc.manifold.pointCount; ++i) {
        auto& cp = cc.points[i];

        // 1. Решаем нормальный импульс (отталкивание)
        phys::Vec2 dv = (b->velocity + phys::Cross(b->angularVelocity, cp.rB)) -
            (a->velocity + phys::Cross(a->angularVelocity, cp.rA));
        float vn = phys::Dot(dv, cc.normal);

        float dPn = cp.normalMass * (-vn + cp.velocityBias);

        // Ограничиваем импульс (он может только толкать, но не притягивать)
        float Pn0 = cp.normalImpulse;
        cp.normalImpulse = std::max(Pn0 + dPn, 0.0f);
        dPn = cp.normalImpulse - Pn0;

        phys::Vec2 Pn = dPn * cc.normal;
        a->velocity -= a->invMass * Pn;
        a->angularVelocity -= a->invInertia * phys::Cross(cp.rA, Pn);
        b->velocity += b->invMass * Pn;
        b->angularVelocity += b->invInertia * phys::Cross(cp.rB, Pn);

        // 2. Решаем тангенциальный импульс (трение)
        dv = (b->velocity + phys::Cross(b->angularVelocity, cp.rB)) -
            (a->velocity + phys::Cross(a->angularVelocity, cp.rA));
        float vt = phys::Dot(dv, tangent);

        float dPt = cp.tangentMass * (-vt);

        // Ограничиваем трение законом Кулона: |Pt| <= friction * Pn
        float maxPt = cc.friction * cp.normalImpulse;
        float Pt0 = cp.tangentImpulse;
        cp.tangentImpulse = phys::Clamp(Pt0 + dPt, -maxPt, maxPt);
        dPt = cp.tangentImpulse - Pt0;

        phys::Vec2 Pt = dPt * tangent;
        a->velocity -= a->invMass * Pt;
        a->angularVelocity -= a->invInertia * phys::Cross(cp.rA, Pt);
        b->velocity += b->invMass * Pt;
        b->angularVelocity += b->invInertia * phys::Cross(cp.rB, Pt);
        //if (vn > 0.0f && cp.normalImpulse > 10.0f) {
        //    // Выведите в консоль: 
        //    // separation (глубина), normalImpulse, vn, и нормаль cc.normal.x / cc.normal.y
        //    std::cout << "Stuck! separation: " << cp.separation
        //        << " impulse: " << cp.normalImpulse
        //        << " normal: (" << cc.normal.x << ", " << cc.normal.y << ")\n";
        //}
    }
}

void PhysicsWorld::prepareContact(ContactConstraint& cc) {
    Rigidbody2D* a = cc.bodyA;
    Rigidbody2D* b = cc.bodyB;

    // 1. Получаем радиусы фигур (для кругов - реальный, для полигонов - skin radius)
    float radiusA = a->shapes[cc.shapeIndexA]->m_radius;
    float radiusB = b->shapes[cc.shapeIndexB]->m_radius;

    // 2. Инициализируем WorldManifold
    phys::WorldManifold wm;
    wm.Initialize(&cc.manifold, a->transform, radiusA, b->transform, radiusB);

    // 3. Забираем мировую нормаль
    cc.normal = wm.normal;

    // Смешиваем материалы
    cc.friction = std::sqrt(a->friction * b->friction);
    cc.restitution = std::max(a->restitution, b->restitution);

    // 4. Настраиваем точки контакта
    for (int i = 0; i < cc.manifold.pointCount; ++i) {
        auto& cp = cc.points[i];

        // Берем мировую точку контакта и глубину проникновения из WorldManifold
        phys::Vec2 contactPoint = wm.points[i];
        cp.separation = wm.separations[i]; // <-- ВОТ ОНА, ГЛУБИНА ПРОНИКНОВЕНИЯ!

        // Векторы от центров масс до точки контакта
        cp.rA = contactPoint - a->transform.p;
        cp.rB = contactPoint - b->transform.p;

        // Вычисляем эффективную массу вдоль нормали
        float rnA = phys::Cross(cp.rA, cc.normal);
        float rnB = phys::Cross(cp.rB, cc.normal);

        float kNormal = a->invMass + b->invMass +
            a->invInertia * rnA * rnA +
            b->invInertia * rnB * rnB;
        cp.normalMass = (kNormal > 0.0f) ? 1.0f / kNormal : 0.0f;

        // Вычисляем эффективную массу вдоль касательной
        phys::Vec2 tangent = phys::Cross(cc.normal, 1.0f);
        float rtA = phys::Cross(cp.rA, tangent);
        float rtB = phys::Cross(cp.rB, tangent);

        float kTangent = a->invMass + b->invMass +
            a->invInertia * rtA * rtA +
            b->invInertia * rtB * rtB;
        cp.tangentMass = (kTangent > 0.0f) ? 1.0f / kTangent : 0.0f;

        // Velocity Bias для упругости (используем относительную скорость)
        phys::Vec2 vA = a->velocity + phys::Cross(a->angularVelocity, cp.rA);
        phys::Vec2 vB = b->velocity + phys::Cross(b->angularVelocity, cp.rB);
        float vRel = phys::Dot(cc.normal, vB - vA);

        cp.velocityBias = 0.0f;
        if (vRel < -phys::velocityThreshold) {
            cp.velocityBias = -cc.restitution * vRel;
        }
    }
}

bool PhysicsWorld::solveContactPosition(ContactConstraint& cc) {
    Rigidbody2D* a = cc.bodyA;
    Rigidbody2D* b = cc.bodyB;
    float minSeparation = 0.0f;

    for (int i = 0; i < cc.manifold.pointCount; ++i) {
        auto& cp = cc.points[i];

        // Теперь используем сохраненную глубину
        float separation = cp.separation;

        // Выталкиваем тела (Baumgarte)
        // linearSlop - это допуск, чтобы не тратить CPU на микро-проникновения
        float C = phys::Clamp(phys::baumgarte * (separation + phys::linearSlop), -phys::maxLinearCorrection, 0.0f);

        float rnA = phys::Cross(cp.rA, cc.normal);
        float rnB = phys::Cross(cp.rB, cc.normal);
        float K = a->invMass + b->invMass + a->invInertia * rnA * rnA + b->invInertia * rnB * rnB;

        float impulse = (K > 0.0f) ? -C / K : 0.0f;

        phys::Vec2 P = impulse * cc.normal;

        // Двигаем позицию и ПОВОРАЧИВАЕМ тело (так как точка контакта может быть не в центре)
        a->transform.p -= a->invMass * P;
        a->transform.q.Set(a->transform.q.GetAngle() - a->invInertia * phys::Cross(cp.rA, P));

        b->transform.p += b->invMass * P;
        b->transform.q.Set(b->transform.q.GetAngle() + b->invInertia * phys::Cross(cp.rB, P));

        minSeparation = std::min(minSeparation, separation);
    }

    // Возвращаем true, если проникновение в пределах нормы (linearSlop * 3)
    return minSeparation >= -3.0f * phys::linearSlop;
}

size_t PhysicsWorld::addBody(Rigidbody2D body) {
    bodies.push_back(std::move(body));
    return bodies.size() - 1;
}


void PhysicsWorld::validateJoints()
{
    for (int i = joints.size() - 1; i >= 0; i--)
    {
        if (joints[i]->GetBodyA() >= bodies.size() || joints[i]->GetBodyB() >= bodies.size())
            deleteJoint(i);
    }
}

void PhysicsWorld::findCollisions(std::vector<ContactConstraint>& contacts) {
    contacts.clear();

    for (size_t i = 0; i < bodies.size(); ++i) {
        for (size_t j = i + 1; j < bodies.size(); ++j) {
            if (areConnectedByJoint(i, j)) continue;
            Rigidbody2D* a = &bodies[i];
            Rigidbody2D* b = &bodies[j];

            if (a->isSleeping && b->isSleeping) continue;
            if (a->type != BodyType::Dynamic && b->type != BodyType::Dynamic) continue;
            if (a->shapes.empty() || b->shapes.empty()) continue;

            // 1. Цикл по всем формам тела A
            for (size_t k = 0; k < a->shapes.size(); ++k) {
                // 2. Цикл по всем формам тела B
                for (size_t p = 0; p < b->shapes.size(); ++p) {
                    phys::Shape* shapeA = a->shapes[k].get();
                    phys::Shape* shapeB = b->shapes[p].get();
                    phys::Shape::Type typeA = shapeA->GetType();
                    phys::Shape::Type typeB = shapeB->GetType();

                    bool isEdgeA = (typeA == phys::Shape::e_edge || typeA == phys::Shape::e_chain);
                    bool isEdgeB = (typeB == phys::Shape::e_edge || typeB == phys::Shape::e_chain);
                    if (isEdgeA && isEdgeB) continue;

                    // Получаем количество сегментов (для обычных фигур это 1)
                    int childCountA = shapeA->GetChildCount();
                    int childCountB = shapeB->GetChildCount();

                    // Проходим по всем дочерним примитивам (актуально для цепочек)
                    for (int childA = 0; childA < childCountA; ++childA) {
                        for (int childB = 0; childB < childCountB; ++childB) {

                            phys::Manifold manifold{};
                            Rigidbody2D* ccBodyA = a;
                            Rigidbody2D* ccBodyB = b;
                            int ccShapeIndexA = k;
                            int ccShapeIndexB = p;

                            if (typeA == phys::Shape::e_circle && typeB == phys::Shape::e_circle) {
                                phys::CollideCircles(&manifold,
                                    static_cast<const phys::CircleShape*>(shapeA), a->transform,
                                    static_cast<const phys::CircleShape*>(shapeB), b->transform);
                            }
                            else if (typeA == phys::Shape::e_polygon && typeB == phys::Shape::e_polygon) {
                                phys::CollidePolygons(&manifold,
                                    static_cast<const phys::PolygonShape*>(shapeA), a->transform,
                                    static_cast<const phys::PolygonShape*>(shapeB), b->transform);
                            }
                            else if (typeA == phys::Shape::e_polygon && typeB == phys::Shape::e_circle) {
                                phys::CollidePolygonAndCircle(&manifold,
                                    static_cast<const phys::PolygonShape*>(shapeA), a->transform,
                                    static_cast<const phys::CircleShape*>(shapeB), b->transform);
                            }
                            else if (typeA == phys::Shape::e_circle && typeB == phys::Shape::e_polygon) {
                                phys::CollidePolygonAndCircle(&manifold,
                                    static_cast<const phys::PolygonShape*>(shapeB), b->transform,
                                    static_cast<const phys::CircleShape*>(shapeA), a->transform);
                                // Меняем местами, так как Box2D считал от Полигона (B)
                                ccBodyA = b;
                                ccBodyB = a;

                                ccShapeIndexA = p;
                                ccShapeIndexB = k;
                            }
                            else if (isEdgeA) {
                                phys::EdgeShape edge; phys::Transform edgeXf;
                                GetEdgeFromShape(shapeA, childA, edge, a->transform, edgeXf);

                                if (typeB == phys::Shape::e_circle) {
                                    phys::CollideEdgeAndCircle(&manifold, &edge, edgeXf,
                                        static_cast<const phys::CircleShape*>(shapeB), b->transform);
                                }
                                else {
                                    phys::CollideEdgeAndPolygon(&manifold, &edge, edgeXf,
                                        static_cast<const phys::PolygonShape*>(shapeB), b->transform);
                                }
                            }
                            else if (isEdgeB) {
                                phys::EdgeShape edge; phys::Transform edgeXf;
                                GetEdgeFromShape(shapeB, childB, edge, b->transform, edgeXf);

                                if (typeA == phys::Shape::e_circle) {
                                    phys::CollideEdgeAndCircle(&manifold, &edge, edgeXf,
                                        static_cast<const phys::CircleShape*>(shapeA), a->transform);
                                }
                                else {
                                    phys::CollideEdgeAndPolygon(&manifold, &edge, edgeXf,
                                        static_cast<const phys::PolygonShape*>(shapeA), a->transform);
                                }
                                // ВАЖНО: Цепочка была первым аргументом, поэтому она стала A в манифолде!
                                ccBodyA = b; // Цепочка
                                ccBodyB = a; // Полигон/Круг

                                ccShapeIndexA = p;
                                ccShapeIndexB = k;
                            }

                            if (manifold.pointCount > 0) {
                                if (a->isSleeping) { a->isSleeping = false; a->sleepTimer = 0.0f; }
                                if (b->isSleeping) { b->isSleeping = false; b->sleepTimer = 0.0f; }

                                ContactConstraint cc{};
                                cc.bodyA = ccBodyA;
                                cc.bodyB = ccBodyB;
                                cc.manifold = manifold;
                                prepareContact(cc);
                                cc.childA = childA;
                                cc.childB = childB;
                                cc.shapeIndexA = ccShapeIndexA; // ЗАПОМИНАЕМ ФОРМУ
                                cc.shapeIndexB = ccShapeIndexB; // ЗАПОМИНАЕМ ФОРМУ
                                contacts.push_back(cc);
                            }
                        }   //Цикл по дочемним примитивам формы Б (для цепочек)
                    }   //Цикл по дочемним примитивам формы А (для цепочек)
                }   //Цикл по формам тела Б  (Для составных тел)
            }   //Цикл по формам тела А (Для составных тел)
        }   //Цикл по телам (часть 2)
    }   //Цикл по телам (часть 1)
}

size_t PhysicsWorld::addStaticBox(glm::vec2 center, glm::vec2 halfExtents) {
    Rigidbody2D body;
    body.transform.p = phys::Vec2(center.x, center.y);
    body.transform.q.SetIdentity();

    body.type = BodyType::Static;
    body.mass = 0.0f;
    body.invMass = 0.0f;
    body.inertia = 0.0f;
    body.invInertia = 0.0f;

    auto shape = std::make_unique<phys::PolygonShape>();
    shape->SetAsBox(halfExtents.x, halfExtents.y);

    // Перемещаем его в вектор базовых указателей (работает благодаря виртуальному деструктору)
    body.shapes.push_back(std::move(shape));

    bodies.push_back(std::move(body));

    // Возвращаем индекс только что добавленного тела
    return bodies.size() - 1;
}

void PhysicsWorld::matchAndTransferImpulses(std::vector<ContactConstraint>& newContacts) {
    for (auto& newCc : newContacts) {
        for (auto& oldCc : m_persistentContacts) {
            if (oldCc.bodyA != newCc.bodyA || oldCc.bodyB != newCc.bodyB) continue;
            if (oldCc.childA != newCc.childA || oldCc.childB != newCc.childB) continue;
            if (oldCc.shapeIndexA != newCc.shapeIndexA || oldCc.shapeIndexB != newCc.shapeIndexB) continue;

            for (int i = 0; i < newCc.manifold.pointCount; ++i) {
                for (int j = 0; j < oldCc.manifold.pointCount; ++j) {
                    if (newCc.manifold.points[i].id.key == oldCc.manifold.points[j].id.key) {
                        newCc.points[i].normalImpulse = oldCc.points[j].normalImpulse;
                        newCc.points[i].tangentImpulse = oldCc.points[j].tangentImpulse;
                        break;
                    }
                }
            }
            break; // нужная пара (тела + дети) найдена
        }
    }
}

phys::Joint* PhysicsWorld::addJoint(const phys::JointDef* def) {
    std::unique_ptr<phys::Joint> newJoint = phys::Joint::Create(def);
    if (!newJoint) {
        return nullptr; // Или throw std::invalid_argument("Unknown joint type");
    }
    joints.push_back(std::move(newJoint));
    return joints.back().get();
}

void PhysicsWorld::deleteJoint(size_t index)
{
    if (index < joints.size()) {
        joints.erase(joints.begin() + index);
    }
}

float PhysicsWorld::getTotalEnergy() const {
    float totalEnergy = 0.0f;

    // 1. Кинетическая и гравитационная
    for (const auto& body : bodies) {
        if (body.type != BodyType::Dynamic) continue;

        // Кинетическая
        float v2 = phys::Dot(body.velocity, body.velocity);
        totalEnergy += 0.5f * body.mass * v2;
        totalEnergy += 0.5f * body.inertia * (body.angularVelocity * body.angularVelocity);

        // Гравитационная (считаем y=0 самой высокой точкой)
        if (gravitySettings.enableDownward) {
            // Ось Y у нас вниз, поэтому потенциальная энергия = m * g * y
            totalEnergy += body.mass * gravitySettings.downwardStrength * (2000-body.transform.p.y);
        }
    }

    // 2. Энергия пружин
    for (int i = 0; i < joints.size(); i++) {
        if (joints[i]->GetType() == phys::e_distanceJoint) {
            phys::DistanceJoint* distJoint = static_cast<phys::DistanceJoint*>(joints[i].get());

            // Если это мягкая пружина (frequencyHz > 0)
            if (distJoint->GetFrequency() > 0.0f) {
                float f = distJoint->GetFrequency();
                float omega = 2.0f * phys::pi * f;

                // Эффективную массу можно взять из m_mass самого джойнта
                //float k = m_eff * omega ^ 2;
                float k = (1.0f / distJoint->GetMass())* omega* omega;

                // Текущая длина
                phys::Vec2 pA = bodies[distJoint->m_bodyA].transform.p + phys::Mul(bodies[distJoint->m_bodyA].transform.q, distJoint->GetLocalAnchorA());
                phys::Vec2 pB = bodies[distJoint->m_bodyB].transform.p + phys::Mul(bodies[distJoint->m_bodyB].transform.q, distJoint->GetLocalAnchorB());
                float currentLength = (pB - pA).Length();

                float stretch = currentLength - distJoint->GetRestLength();
                totalEnergy += 0.5f * k * stretch * stretch;
            }
        }
    }

    return totalEnergy;
}

bool PhysicsWorld::areConnectedByJoint(size_t bodyAIndex, size_t bodyBIndex) const {
    for (int i = 0; i < joints.size(); i++) {
        // Если collideConnected = true, то им МОЖНО сталкиваться
        if (joints[i]->GetCollideConnected()) continue;

        // Проверяем, совпадают ли индексы (в любом порядке)
        if ((joints[i]->GetBodyA() == bodyAIndex && joints[i]->GetBodyB() == bodyBIndex) ||
            (joints[i]->GetBodyA() == bodyBIndex && joints[i]->GetBodyB() == bodyAIndex)) {
            return true; // Они связаны, сталкиваться нельзя
        }
    }
    return false;
}

void PhysicsWorld::clampVelocities() {
    for (auto& body : bodies) {
        if (body.type != BodyType::Dynamic) continue;

        // Ограничение линейной скорости
        float v2 = body.velocity.LengthSquared();
        if (v2 > MAX_LINEAR_VELOCITY * MAX_LINEAR_VELOCITY) {
            body.velocity *= MAX_LINEAR_VELOCITY / std::sqrt(v2);
        }

        // Ограничение угловой скорости
        body.angularVelocity = phys::Clamp(body.angularVelocity, -MAX_ANGULAR_VELOCITY, MAX_ANGULAR_VELOCITY);
    }
}

// В PhysicsWorld.cpp
std::vector<uint32_t> PhysicsWorld::removeBodies(const std::vector<size_t>& indicesToRemove) {
    // Карта: старый индекс -> новый индекс (или UINT32_MAX, если удален)
    std::vector<uint32_t> indexMap(bodies.size(), UINT32_MAX);
    if (indicesToRemove.empty()) return indexMap;

    // 1. Удаляем джойнты, привязанные к удаляемым телам
    for (int i = joints.size() - 1; i >= 0; --i) {
        bool removeJoint = false;
        for (size_t idx : indicesToRemove) {
            if (joints[i]->GetBodyA() == idx || joints[i]->GetBodyB() == idx) {
                removeJoint = true; break;
            }
        }
        if (removeJoint) {
            joints.erase(joints.begin() + i);
        }
    }

    // 2. Удаляем тела и строим карту
    size_t newIdx = 0;
    for (size_t i = 0; i < bodies.size(); ++i) {
        bool toRemove = false;
        for (size_t idx : indicesToRemove) {
            if (i == idx) { toRemove = true; break; }
        }

        if (!toRemove) {
            if (i != newIdx)
                bodies[newIdx] = std::move(bodies[i]);
            indexMap[i] = newIdx++; // Запоминаем, куда переехало тело
        }
    }
    bodies.resize(newIdx);

    // 3. Обновляем индексы в оставшихся джойнтах (используя карту)
    for (int i = joints.size() - 1; i >= 0; --i) {
        if (joints[i]->GetBodyA() != UINT32_MAX && indexMap[joints[i]->GetBodyA()] != UINT32_MAX)
            joints[i]->SetBodyA(indexMap[joints[i]->GetBodyA()]); // Нужны сеттеры в Joint
        if (joints[i]->GetBodyB() != UINT32_MAX && indexMap[joints[i]->GetBodyB()] != UINT32_MAX)
            joints[i]->SetBodyB(indexMap[joints[i]->GetBodyB()]);
    }

    // 4. Очищаем кэш контактов (там сырые указатели, они стали невалидными)
    m_persistentContacts.clear();

    return indexMap;
}

void PhysicsWorld::clearPersistentContacts()
{
    m_persistentContacts.clear();
}
