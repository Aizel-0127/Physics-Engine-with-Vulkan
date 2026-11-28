/*
* Copyright (c) 2006-2011 Erin Catto http://www.box2d.org
*
* This software is provided 'as-is', without any express or implied
* warranty.  In no event will the authors be held liable for any damages
* arising from the use of this software.
* Permission is granted to anyone to use this software for any purpose,
* including commercial applications, and to alter it and redistribute it
* freely, subject to the following restrictions:
* 1. The origin of this software must not be misrepresented; you must not
* claim that you wrote the original software. If you use this software
* in a product, an acknowledgment in the product documentation would be
* appreciated but is not required.
* 2. Altered source versions must be plainly marked as such, and must not be
* misrepresented as being the original software.
* 3. This notice may not be removed or altered from any source distribution.
* 
* THIS IS ALTERED VERSION OF ORIGINAL LIBRARY Box2D
*/

#include "DistanceJoint.h"
//#include "../../PhysicsWorld.h"

namespace phys
{

// 1-D constrained system
// m (v2 - v1) = lambda
// v2 + (beta/h) * x1 + gamma * lambda = 0, gamma has units of inverse mass.
// x2 = x1 + h * v2

// 1-D mass-damper-spring system
// m (v2 - v1) + h * d * v2 + h * k * 

// C = norm(p2 - p1) - L
// u = (p2 - p1) / norm(p2 - p1)
// Cdot = dot(u, v2 + cross(w2, r2) - v1 - cross(w1, r1))
// J = [-u -cross(r1, u) u cross(r2, u)]
// K = J * invM * JT
//   = invMass1 + invI1 * cross(r1, u)^2 + invMass2 + invI2 * cross(r2, u)^2

void DistanceJointDef::Initialize(std::vector<Rigidbody2D>& bodies, uint32 b1, uint32 b2,
								  const Vec2& anchor1, const Vec2& anchor2)
{
	bodyA = b1;
	bodyB = b2;
	localAnchorA = bodies[bodyA].GetLocalPoint(anchor1);
	localAnchorB = bodies[bodyB].GetLocalPoint(anchor2);
	Vec2 d = anchor2 - anchor1;
	length = d.Length();
}

DistanceJoint::DistanceJoint(const DistanceJointDef* def)
: Joint(def)
{
	m_localAnchorA = def->localAnchorA;
	m_localAnchorB = def->localAnchorB;
	m_length = def->length;
	m_frequencyHz = def->frequencyHz;
	m_dampingRatio = def->dampingRatio;
	m_impulse = 0.0f;
	m_gamma = 0.0f;
	m_bias = 0.0f;
}

float32 DistanceJoint::GetLength(std::vector<Rigidbody2D>& bodies) const
{
    // 2. Получаем позиции и углы из трансформаций
    phys::Vec2 cA = bodies[m_bodyA].transform.p;
    phys::Rot qA = bodies[m_bodyA].transform.q;
    phys::Vec2 vA = bodies[m_bodyA].velocity;
    float wA = bodies[m_bodyA].angularVelocity;

    phys::Vec2 cB = bodies[m_bodyB].transform.p;
    phys::Rot qB = bodies[m_bodyB].transform.q;
    phys::Vec2 vB = bodies[m_bodyB].velocity;
    float wB = bodies[m_bodyB].angularVelocity;

    // Поскольку центр масс совпадает с центром тела, локальный центр = (0,0)
    // m_localCenterA и m_localCenterB считаем нулевыми
    phys::Vec2 localCenterA = bodies[m_bodyA].localCenter;
    phys::Vec2 localCenterB = bodies[m_bodyB].localCenter;

    // 3. Вычисляем радиус-векторы от центра масс до якорей
    Vec2 m_rA1 = phys::Mul(qA, m_localAnchorA - localCenterA);
    Vec2 m_rB1 = phys::Mul(qB, m_localAnchorB - localCenterB);

    // Вектор между якорями
    Vec2 m_u1 = cB + m_rB1 - cA - m_rA1;

    // 4. Обработка сингулярности (если якоря совпали)
    float length = m_u1.Length();

    return length - m_length;
}

void DistanceJoint::InitVelocityConstraints(std::vector<Rigidbody2D>& bodies, float dt, float dtRatio, bool warmStarting)
{
    // 1. Берем параметры масс и инерции прямо из тел
    m_invMassA = bodies[m_bodyA].invMass;
    m_invMassB = bodies[m_bodyB].invMass;
    m_invIA = bodies[m_bodyA].invInertia;
    m_invIB = bodies[m_bodyB].invInertia;

    // 2. Получаем позиции и углы из трансформаций
    phys::Vec2 cA = bodies[m_bodyA].transform.p;
    phys::Rot qA = bodies[m_bodyA].transform.q;
    phys::Vec2 vA = bodies[m_bodyA].velocity;
    float wA = bodies[m_bodyA].angularVelocity;

    phys::Vec2 cB = bodies[m_bodyB].transform.p;
    phys::Rot qB = bodies[m_bodyB].transform.q;
    phys::Vec2 vB = bodies[m_bodyB].velocity;
    float wB = bodies[m_bodyB].angularVelocity;

    // Поскольку центр масс совпадает с центром тела, локальный центр = (0,0)
    // m_localCenterA и m_localCenterB считаем нулевыми
    phys::Vec2 localCenterA = bodies[m_bodyA].localCenter;
    phys::Vec2 localCenterB = bodies[m_bodyB].localCenter;

    // 3. Вычисляем радиус-векторы от центра масс до якорей
    m_rA = phys::Mul(qA, m_localAnchorA - localCenterA);
    m_rB = phys::Mul(qB, m_localAnchorB - localCenterB);

    // Вектор между якорями
    m_u = cB + m_rB - cA - m_rA;

    // 4. Обработка сингулярности (если якоря совпали)
    float length = m_u.Length();
    if (length > phys::linearSlop)
    {
        m_u *= 1.0f / length;
    }
    else
    {
        m_u.Set(0.0f, 0.0f);
    }

    // 5. Вычисляем эффективную массу
    float crAu = phys::Cross(m_rA, m_u);
    float crBu = phys::Cross(m_rB, m_u);
    float invMass = m_invMassA + m_invIA * crAu * crAu + m_invMassB + m_invIB * crBu * crBu;

    m_mass = invMass != 0.0f ? 1.0f / invMass : 0.0f;

    // 6. Обработка пружины (если frequencyHz > 0)
    //if (m_frequencyHz > 0.0f)
    //{
    //    float C = length - m_length;

    //    float omega = 2.0f * phys::pi * m_frequencyHz;
    //    float d = 2.0f * m_mass * m_dampingRatio * omega;
    //    float k = m_mass * omega * omega;

    //    // "Магические" формулы Box2D для стабильности пружины
    //    float h = dt;
    //    m_gamma = h * (d + h * k);
    //    m_gamma = m_gamma != 0.0f ? 1.0f / m_gamma : 0.0f;
    //    m_bias = C * h * k * m_gamma;

    //    invMass += m_gamma;
    //    m_mass = invMass != 0.0f ? 1.0f / invMass : 0.0f;
    //}
    //else
    //{
    //    m_gamma = 0.0f;
    //    m_bias = 0.0f;
    //}

    // 7. Warm Starting (прогрев)
    if (warmStarting)
    {
        // Масштабируем импульс на ratio времени
        m_impulse *= dtRatio;

        phys::Vec2 P = m_impulse * m_u;

        vA -= m_invMassA * P;
        wA -= m_invIA * phys::Cross(m_rA, P);

        vB += m_invMassB * P;
        wB += m_invIB * phys::Cross(m_rB, P);
    }
    else
    {
        m_impulse = 0.0f;
    }

    // 8. Сохраняем обновленные скорости обратно в тела
    bodies[m_bodyA].velocity = vA;
    bodies[m_bodyA].angularVelocity = wA;
    bodies[m_bodyB].velocity = vB;
    bodies[m_bodyB].angularVelocity = wB;
}

void DistanceJoint::ApplySpringForces(std::vector<Rigidbody2D>& bodies) {
    // Если это не пружина, ничего не делаем
    if (m_frequencyHz <= 0.0f) return;

    Rigidbody2D* a = &bodies[m_bodyA];
    Rigidbody2D* b = &bodies[m_bodyB];

    // 1. Находим мировые координаты якорей
    phys::Vec2 pA = a->transform.p + phys::Mul(a->transform.q, m_localAnchorA - a->localCenter);
    phys::Vec2 pB = b->transform.p + phys::Mul(b->transform.q, m_localAnchorB - b->localCenter);

    // 2. Текущая длина и направление
    phys::Vec2 d = pB - pA;
    float currentLength = d.Length();
    if (currentLength < 0.0001f) return; // Защита от деления на ноль
    phys::Vec2 u = { d.x / currentLength, d.y / currentLength };

    // 3. Относительная скорость вдоль оси пружины (для демпфирования)
    phys::Vec2 vA = a->velocity + phys::Cross(a->angularVelocity, pA - a->transform.p);
    phys::Vec2 vB = b->velocity + phys::Cross(b->angularVelocity, pB - b->transform.p);
    float relativeVelocity = phys::Dot(vB - vA, u);

    // 4. Эффективная масса (для расчета жесткости и демпфирования)
    float invMass = a->invMass + b->invMass;
    float m_eff = (invMass > 0.0f) ? (1.0f / invMass) : 1.0f;

    // 5. Вычисляем жесткость (k) и коэффициент демпфирования (c) по формулам физики
    float omega = 2.0f * phys::pi * m_frequencyHz;
    float k = m_eff * omega * omega;
    float c = 2.0f * m_eff * m_dampingRatio * omega;

    // 6. Закон Гука + Сила демпфирования
    float stretch = currentLength - m_length;
    float forceMagnitude = -k * stretch - c * relativeVelocity;

    phys::Vec2 force = forceMagnitude * u;

    // 7. Прикладываем силу к телам в точках крепления
    if (a->type == BodyType::Dynamic) {
        a->forceAccumulator -= force;
        a->torque -= phys::Cross(pA - a->transform.p, force);
    }
    if (b->type == BodyType::Dynamic) {
        b->forceAccumulator += force;
        b->torque += phys::Cross(pB - b->transform.p, force);
    }
}

void DistanceJoint::SolveVelocityConstraints(std::vector<Rigidbody2D>& bodies)
{
    if (m_frequencyHz > 0.0f)
    {
        // Мягкие пружинные связи не требуют позиционной коррекции
        return;
    }
    // 1. Берем текущие скорости из тел
    phys::Vec2 vA = bodies[m_bodyA].velocity;
    float wA = bodies[m_bodyA].angularVelocity;
    phys::Vec2 vB = bodies[m_bodyB].velocity;
    float wB = bodies[m_bodyB].angularVelocity;

    // 2. Вычисляем скорость точек крепления (Cdot)
    // Cdot = dot(u, v + cross(w, r))
    phys::Vec2 vpA = vA + phys::Cross(wA, m_rA);
    phys::Vec2 vpB = vB + phys::Cross(wB, m_rB);
    float Cdot = phys::Dot(m_u, vpB - vpA);

    // 3. Вычисляем импульс
    float impulse = -m_mass * (Cdot + m_bias + m_gamma * m_impulse);
    m_impulse += impulse;

    // 4. Применяем импульс к телам
    phys::Vec2 P = impulse * m_u;

    vA -= m_invMassA * P;
    wA -= m_invIA * phys::Cross(m_rA, P);

    vB += m_invMassB * P;
    wB += m_invIB * phys::Cross(m_rB, P);

    // 5. Возвращаем обновленные скорости обратно в тела
    bodies[m_bodyA].velocity = vA;
    bodies[m_bodyA].angularVelocity = wA;

    bodies[m_bodyB].velocity = vB;
    bodies[m_bodyB].angularVelocity = wB;
}

bool DistanceJoint::SolvePositionConstraints(std::vector<Rigidbody2D>& bodies)
{
    if (m_frequencyHz > 0.0f)
    {
        // Мягкие пружинные связи не требуют позиционной коррекции
        return true;
    }

    // 1. Получаем текущие позиции и углы
    phys::Vec2 cA = bodies[m_bodyA].transform.p;
    phys::Rot qA = bodies[m_bodyA].transform.q;

    phys::Vec2 cB = bodies[m_bodyB].transform.p;
    phys::Rot qB = bodies[m_bodyB].transform.q;

    // Локальные центры масс у нас (0,0)
    phys::Vec2 rA = phys::Mul(qA, m_localAnchorA - bodies[m_bodyA].localCenter);
    phys::Vec2 rB = phys::Mul(qB, m_localAnchorB - bodies[m_bodyB].localCenter);

    phys::Vec2 u = cB + rB - cA - rA;

    // 2. Вычисляем ошибку расстояния
    float length = u.Normalize(); // Normalize() возвращает исходную длину
    float C = length - m_length;

    // Ограничиваем коррекцию, чтобы не было "взрывов"
    C = phys::Clamp(C, -phys::maxLinearCorrection, phys::maxLinearCorrection);

    // 3. Вычисляем корректирующий импульс
    float impulse = -m_mass * C;
    phys::Vec2 P = impulse * u;

    // 4. Двигаем тела и поворачиваем их
    cA -= m_invMassA * P;
    bodies[m_bodyA].transform.q.Set(qA.GetAngle() - m_invIA * phys::Cross(rA, P));

    cB += m_invMassB * P;
    bodies[m_bodyB].transform.q.Set(qB.GetAngle() + m_invIB * phys::Cross(rB, P));

    // 5. Записываем новые позиции
    bodies[m_bodyA].transform.p = cA;
    bodies[m_bodyB].transform.p = cB;

    // Возвращаем true, если ошибка в пределах допустимого (linearSlop)
    return phys::Abs(C) < phys::linearSlop;
}

Vec2 DistanceJoint::GetAnchorA(std::vector<Rigidbody2D>& bodies) const
{
	return bodies[m_bodyA].GetWorldPoint(m_localAnchorA);
}

Vec2 DistanceJoint::GetAnchorB(std::vector<Rigidbody2D>& bodies) const
{
	return bodies[m_bodyB].GetWorldPoint(m_localAnchorB);
}

Vec2 DistanceJoint::GetReactionForce(float32 inv_dt) const
{
	Vec2 F = (inv_dt * m_impulse) * m_u;
	return F;
}

float32 DistanceJoint::GetReactionTorque(float32 inv_dt) const
{
	PHYS_NOT_USED(inv_dt);
	return 0.0f;
}

} // namespace phys
