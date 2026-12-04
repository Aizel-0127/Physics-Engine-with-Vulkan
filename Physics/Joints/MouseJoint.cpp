/*
* Copyright (c) 2006-2007 Erin Catto http://www.box2d.org
*
* THIS IS ALTERED VERSION OF ORIGINAL LIBRARY Box2D
*/

#include "MouseJoint.h"

namespace phys
{

    // p = attached point, m = mouse point
    // C = p - m
    // Cdot = v + cross(w, r)
    // J = [I r_skew]

    MouseJoint::MouseJoint(const MouseJointDef* def)
        : Joint(def)
    {
        m_localAnchorB = def->localAnchorB;
        m_targetA = def->target;

        m_maxForce = def->maxForce;
        m_impulse.SetZero();

        m_frequencyHz = def->frequencyHz;
        m_dampingRatio = def->dampingRatio;

        m_beta = 0.0f;
        m_gamma = 0.0f;
        dt_curr = 0.0f;
    }

    void MouseJoint::SetTarget(const Vec2& target)
    {
        // В этой адаптации SetAwake не вызываем (см. комментарии в RevoluteJoint).
        // Вызывающий код должен сам разбудить тело, если оно спит.
        m_targetA = target;
    }

    void MouseJoint::InitVelocityConstraints(std::vector<Rigidbody2D>& bodies,
        float dt, float dtRatio, bool warmStarting)
    {
        dt_curr = dt;

        m_invMassB = bodies[m_bodyB].invMass;
        m_invIB = bodies[m_bodyB].invInertia;

        Vec2  cB = bodies[m_bodyB].transform.p;
        float aB = bodies[m_bodyB].GetAngle();
        Vec2  vB = bodies[m_bodyB].velocity;
        float wB = bodies[m_bodyB].angularVelocity;

        Rot qB(aB);

        Vec2 localCenterB = bodies[m_bodyB].localCenter;

        float mass = bodies[m_bodyB].mass;

        // Frequency
        float omega = 2.0f * pi * m_frequencyHz;

        // Damping coefficient
        float d = 2.0f * mass * m_dampingRatio * omega;

        // Spring stiffness
        float k = mass * (omega * omega);

        // gamma имеет размерность обратной массы, beta — обратного времени
        float h = dt;
        assert(d + h * k > epsilon);
        m_gamma = h * (d + h * k);
        if (m_gamma != 0.0f)
        {
            m_gamma = 1.0f / m_gamma;
        }
        m_beta = h * k * m_gamma;

        // Эффективная матрица массы
        m_rB = Mul(qB, m_localAnchorB - localCenterB);

        Mat22 K;
        K.ex.x = m_invMassB + m_invIB * m_rB.y * m_rB.y + m_gamma;
        K.ex.y = -m_invIB * m_rB.x * m_rB.y;
        K.ey.x = K.ex.y;
        K.ey.y = m_invMassB + m_invIB * m_rB.x * m_rB.x + m_gamma;

        m_mass = K.GetInverse();

        m_C = cB + m_rB - m_targetA;
        m_C *= m_beta;

        // Немного гасим угловую скорость (как в оригинале)
        wB *= 0.98f;

        if (warmStarting)
        {
            m_impulse *= dtRatio;
            vB += m_invMassB * m_impulse;
            wB += m_invIB * Cross(m_rB, m_impulse);
        }
        else
        {
            m_impulse.SetZero();
        }

        bodies[m_bodyB].velocity = vB;
        bodies[m_bodyB].angularVelocity = wB;
    }

    void MouseJoint::SolveVelocityConstraints(std::vector<Rigidbody2D>& bodies)
    {
        Vec2  vB = bodies[m_bodyB].velocity;
        float wB = bodies[m_bodyB].angularVelocity;

        // Cdot = v + cross(w, r)
        Vec2 Cdot = vB + Cross(wB, m_rB);
        Vec2 impulse = Mul(m_mass, -(Cdot + m_C + m_gamma * m_impulse));

        Vec2 oldImpulse = m_impulse;
        m_impulse += impulse;
        float maxImpulse = dt_curr * m_maxForce;
        if (m_impulse.LengthSquared() > maxImpulse * maxImpulse)
        {
            m_impulse *= maxImpulse / m_impulse.Length();
        }
        impulse = m_impulse - oldImpulse;

        vB += m_invMassB * impulse;
        wB += m_invIB * Cross(m_rB, impulse);

        bodies[m_bodyB].velocity = vB;
        bodies[m_bodyB].angularVelocity = wB;
    }

    bool MouseJoint::SolvePositionConstraints(std::vector<Rigidbody2D>& bodies)
    {
        PHYS_NOT_USED(bodies);
        return true;
    }

    Vec2 MouseJoint::GetAnchorA(std::vector<Rigidbody2D>& bodies) const
    {
        PHYS_NOT_USED(bodies);
        return m_targetA;
    }

    Vec2 MouseJoint::GetAnchorB(std::vector<Rigidbody2D>& bodies) const
    {
        return bodies[m_bodyB].GetWorldPoint(m_localAnchorB);
    }

    Vec2 MouseJoint::GetReactionForce(float32 inv_dt) const
    {
        return inv_dt * m_impulse;
    }

    float32 MouseJoint::GetReactionTorque(float32 inv_dt) const
    {
        PHYS_NOT_USED(inv_dt);
        return 0.0f;
    }

} // namespace phys