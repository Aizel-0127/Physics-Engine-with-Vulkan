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

#include "RevoluteJoint.h"
//#include "../../PhysicsWorld.h"

namespace phys
{

// Point-to-point constraint
// C = p2 - p1
// Cdot = v2 - v1
//      = v2 + cross(w2, r2) - v1 - cross(w1, r1)
// J = [-I -r1_skew I r2_skew ]
// Identity used:
// w k % (rx i + ry j) = w * (-ry i + rx j)

// Motor constraint
// Cdot = w2 - w1
// J = [0 0 -1 0 0 1]
// K = invI1 + invI2

void RevoluteJointDef::Initialize(std::vector<Rigidbody2D>& bodies, uint32 bA, uint32 bB, const Vec2& anchor)
{
	bodyA = bA;
	bodyB = bB;
	localAnchorA = bodies[bodyA].GetLocalPoint(anchor);
	localAnchorB = bodies[bodyB].GetLocalPoint(anchor);
	referenceAngle = bodies[bodyB].GetAngle() - bodies[bodyA].GetAngle();
}

RevoluteJoint::RevoluteJoint(const RevoluteJointDef* def)
: Joint(def)
{
	m_localAnchorA = def->localAnchorA;
	m_localAnchorB = def->localAnchorB;
	m_referenceAngle = def->referenceAngle;

	m_impulse.SetZero();
	m_motorImpulse = 0.0f;

	m_lowerAngle = def->lowerAngle;
	m_upperAngle = def->upperAngle;
	m_maxMotorTorque = def->maxMotorTorque;
	m_motorSpeed = def->motorSpeed;
	m_enableLimit = def->enableLimit;
	m_enableMotor = def->enableMotor;
	m_limitState = e_inactiveLimit;
}

void RevoluteJoint::InitVelocityConstraints(std::vector<Rigidbody2D>& bodies, float dt, float dtRatio, bool warmStarting)
{
	dt_curr = dt;
	m_invMassA = bodies[m_bodyA].invMass;
	m_invMassB = bodies[m_bodyB].invMass;
	m_invIA = bodies[m_bodyA].invInertia;
	m_invIB = bodies[m_bodyB].invInertia;

	float aA = bodies[m_bodyA].transform.q.GetAngle();
	float aB = bodies[m_bodyB].transform.q.GetAngle();

	phys::Vec2 vA = bodies[m_bodyA].velocity;
	float wA = bodies[m_bodyA].angularVelocity;
	phys::Vec2 vB = bodies[m_bodyB].velocity;
	float wB = bodies[m_bodyB].angularVelocity;

	phys::Rot qA(aA), qB(aB);

	phys::Vec2 localCenterA = bodies[m_bodyA].localCenter;
	phys::Vec2 localCenterB = bodies[m_bodyB].localCenter;

	m_rA = phys::Mul(qA, m_localAnchorA - localCenterA);
	m_rB = phys::Mul(qB, m_localAnchorB - localCenterB);

	float mA = m_invMassA, mB = m_invMassB;
	float iA = m_invIA, iB = m_invIB;

	bool fixedRotation = (iA + iB == 0.0f);

	// Вычисляем матрицу K (3x3)
	// J = [-I -r1_skew I r2_skew]
	//     [ 0       -1 0       1]
	m_mass.ex.x = mA + mB + m_rA.y * m_rA.y * iA + m_rB.y * m_rB.y * iB;
	m_mass.ey.x = -m_rA.y * m_rA.x * iA - m_rB.y * m_rB.x * iB;
	m_mass.ez.x = -m_rA.y * iA - m_rB.y * iB;

	m_mass.ex.y = m_mass.ey.x;
	m_mass.ey.y = mA + mB + m_rA.x * m_rA.x * iA + m_rB.x * m_rB.x * iB;
	m_mass.ez.y = m_rA.x * iA + m_rB.x * iB;

	m_mass.ex.z = m_mass.ez.x;
	m_mass.ey.z = m_mass.ez.y;
	m_mass.ez.z = iA + iB;

	// Эффективная масса для мотора (угловая)
	m_motorMass = iA + iB;
	if (m_motorMass > 0.0f) {
		m_motorMass = 1.0f / m_motorMass;
	}

	if (m_enableMotor == false || fixedRotation) {
		m_motorImpulse = 0.0f;
	}

	// Обработка лимитов
	if (m_enableLimit && fixedRotation == false) {
		float jointAngle = aB - aA - m_referenceAngle;

		if (phys::Abs(m_upperAngle - m_lowerAngle) < 2.0f * phys::angularSlop) {
			m_limitState = e_equalLimits;
		}
		else if (jointAngle <= m_lowerAngle) {
			if (m_limitState != e_atLowerLimit) {
				m_impulse.z = 0.0f;
			}
			m_limitState = e_atLowerLimit;
		}
		else if (jointAngle >= m_upperAngle) {
			if (m_limitState != e_atUpperLimit) {
				m_impulse.z = 0.0f;
			}
			m_limitState = e_atUpperLimit;
		}
		else {
			m_limitState = e_inactiveLimit;
			m_impulse.z = 0.0f;
		}
	}
	else {
		m_limitState = e_inactiveLimit;
	}

	// Warm Starting
	if (warmStarting) {
		m_impulse *= dtRatio;
		m_motorImpulse *= dtRatio;

		phys::Vec2 P(m_impulse.x, m_impulse.y);

		vA -= mA * P;
		wA -= iA * (phys::Cross(m_rA, P) + m_motorImpulse + m_impulse.z);

		vB += mB * P;
		wB += iB * (phys::Cross(m_rB, P) + m_motorImpulse + m_impulse.z);
	}
	else {
		m_impulse.SetZero();
		m_motorImpulse = 0.0f;
	}

	// Сохраняем результаты обратно в тела
	bodies[m_bodyA].velocity = vA;
	bodies[m_bodyA].angularVelocity = wA;
	bodies[m_bodyB].velocity = vB;
	bodies[m_bodyB].angularVelocity = wB;
}

void RevoluteJoint::SolveVelocityConstraints(std::vector<Rigidbody2D>& bodies)
{
	// 1. Берем текущие скорости из тел
	phys::Vec2 vA = bodies[m_bodyA].velocity;
	float wA = bodies[m_bodyA].angularVelocity;
	phys::Vec2 vB = bodies[m_bodyB].velocity;
	float wB = bodies[m_bodyB].angularVelocity;

	float32 mA = m_invMassA, mB = m_invMassB;
	float32 iA = m_invIA, iB = m_invIB;

	bool fixedRotation = (iA + iB == 0.0f);

	// Solve motor constraint.
	if (m_enableMotor && m_limitState != e_equalLimits && fixedRotation == false)
	{
		float32 Cdot = wB - wA - m_motorSpeed;
		float32 impulse = -m_motorMass * Cdot;
		float32 oldImpulse = m_motorImpulse;
		float32 maxImpulse = dt_curr * m_maxMotorTorque;
		m_motorImpulse = Clamp(m_motorImpulse + impulse, -maxImpulse, maxImpulse);
		impulse = m_motorImpulse - oldImpulse;

		wA -= iA * impulse;
		wB += iB * impulse;
	}

	// Solve limit constraint.
	if (m_enableLimit && m_limitState != e_inactiveLimit && fixedRotation == false)
	{
		Vec2 Cdot1 = vB + Cross(wB, m_rB) - vA - Cross(wA, m_rA);
		float32 Cdot2 = wB - wA;
		Vec3 Cdot(Cdot1.x, Cdot1.y, Cdot2);

		Vec3 impulse = -m_mass.Solve33(Cdot);

		if (m_limitState == e_equalLimits)
		{
			m_impulse += impulse;
		}
		else if (m_limitState == e_atLowerLimit)
		{
			float32 newImpulse = m_impulse.z + impulse.z;
			if (newImpulse < 0.0f)
			{
				Vec2 rhs = -Cdot1 + m_impulse.z * Vec2(m_mass.ez.x, m_mass.ez.y);
				Vec2 reduced = m_mass.Solve22(rhs);
				impulse.x = reduced.x;
				impulse.y = reduced.y;
				impulse.z = -m_impulse.z;
				m_impulse.x += reduced.x;
				m_impulse.y += reduced.y;
				m_impulse.z = 0.0f;
			}
			else
			{
				m_impulse += impulse;
			}
		}
		else if (m_limitState == e_atUpperLimit)
		{
			float32 newImpulse = m_impulse.z + impulse.z;
			if (newImpulse > 0.0f)
			{
				Vec2 rhs = -Cdot1 + m_impulse.z * Vec2(m_mass.ez.x, m_mass.ez.y);
				Vec2 reduced = m_mass.Solve22(rhs);
				impulse.x = reduced.x;
				impulse.y = reduced.y;
				impulse.z = -m_impulse.z;
				m_impulse.x += reduced.x;
				m_impulse.y += reduced.y;
				m_impulse.z = 0.0f;
			}
			else
			{
				m_impulse += impulse;
			}
		}

		Vec2 P(impulse.x, impulse.y);

		vA -= mA * P;
		wA -= iA * (Cross(m_rA, P) + impulse.z);

		vB += mB * P;
		wB += iB * (Cross(m_rB, P) + impulse.z);
	}
	else
	{
		// Solve point-to-point constraint
		Vec2 Cdot = vB + Cross(wB, m_rB) - vA - Cross(wA, m_rA);
		Vec2 impulse = m_mass.Solve22(-Cdot);

		m_impulse.x += impulse.x;
		m_impulse.y += impulse.y;

		vA -= mA * impulse;
		wA -= iA * Cross(m_rA, impulse);

		vB += mB * impulse;
		wB += iB * Cross(m_rB, impulse);
	}

	// 5. Возвращаем обновленные скорости обратно в тела
	bodies[m_bodyA].velocity = vA;
	bodies[m_bodyA].angularVelocity = wA;

	bodies[m_bodyB].velocity = vB;
	bodies[m_bodyB].angularVelocity = wB;
}

bool RevoluteJoint::SolvePositionConstraints(std::vector<Rigidbody2D>& bodies)
{
	phys::Vec2 cA = bodies[m_bodyA].transform.p;
	phys::Rot qA = bodies[m_bodyA].transform.q;
	phys::Vec2 cB = bodies[m_bodyB].transform.p;
	phys::Rot qB = bodies[m_bodyB].transform.q;
	float32 aB = bodies[m_bodyB].GetAngle();
	float32 aA = bodies[m_bodyA].GetAngle();


	float32 angularError = 0.0f;
	float32 positionError = 0.0f;

	bool fixedRotation = (m_invIA + m_invIB == 0.0f);

	// Solve angular limit constraint.
	if (m_enableLimit && m_limitState != e_inactiveLimit && fixedRotation == false)
	{
		float32 angle = aB - aA - m_referenceAngle;
		float32 limitImpulse = 0.0f;

		if (m_limitState == e_equalLimits)
		{
			// Prevent large angular corrections
			float32 C = Clamp(angle - m_lowerAngle, -maxAngularCorrection, maxAngularCorrection);
			limitImpulse = -m_motorMass * C;
			angularError = Abs(C);
		}
		else if (m_limitState == e_atLowerLimit)
		{
			float32 C = angle - m_lowerAngle;
			angularError = -C;

			// Prevent large angular corrections and allow some slop.
			C = Clamp(C + angularSlop, -maxAngularCorrection, 0.0f);
			limitImpulse = -m_motorMass * C;
		}
		else if (m_limitState == e_atUpperLimit)
		{
			float32 C = angle - m_upperAngle;
			angularError = C;

			// Prevent large angular corrections and allow some slop.
			C = Clamp(C - angularSlop, 0.0f, maxAngularCorrection);
			limitImpulse = -m_motorMass * C;
		}

		aA -= m_invIA * limitImpulse;
		aB += m_invIB * limitImpulse;
	}

	// Solve point-to-point constraint.
	{
		qA.Set(aA);
		qB.Set(aB);

		phys::Vec2 localCenterA = bodies[m_bodyA].localCenter;
		phys::Vec2 localCenterB = bodies[m_bodyB].localCenter;

		Vec2 rA = phys::Mul(qA, m_localAnchorA - localCenterA);
		Vec2 rB = phys::Mul(qB, m_localAnchorB - localCenterB);

		Vec2 C = cB + rB - cA - rA;
		positionError = C.Length();

		float32 mA = m_invMassA, mB = m_invMassB;
		float32 iA = m_invIA, iB = m_invIB;

		Mat22 K;
		K.ex.x = mA + mB + iA * rA.y * rA.y + iB * rB.y * rB.y;
		K.ex.y = -iA * rA.x * rA.y - iB * rB.x * rB.y;
		K.ey.x = K.ex.y;
		K.ey.y = mA + mB + iA * rA.x * rA.x + iB * rB.x * rB.x;

		Vec2 impulse = -K.Solve(C);

		cA -= mA * impulse;
		aA -= iA * Cross(rA, impulse);

		cB += mB * impulse;
		aB += iB * Cross(rB, impulse);
	}

	// 5. Записываем новые позиции
	bodies[m_bodyA].transform.p = cA;
	bodies[m_bodyB].transform.p = cB;
	bodies[m_bodyA].transform.q = phys::Rot(aA);
	bodies[m_bodyB].transform.q = phys::Rot(aB);
	
	return positionError <= linearSlop && angularError <= angularSlop;
}

Vec2 RevoluteJoint::GetAnchorA(std::vector<Rigidbody2D>& bodies) const
{
	return bodies[m_bodyA].GetWorldPoint(m_localAnchorA);
}

Vec2 RevoluteJoint::GetAnchorB(std::vector<Rigidbody2D>& bodies) const
{
	return bodies[m_bodyB].GetWorldPoint(m_localAnchorB);
}

Vec2 RevoluteJoint::GetReactionForce(float32 inv_dt) const
{
	Vec2 P(m_impulse.x, m_impulse.y);
	return inv_dt * P;
}

float32 RevoluteJoint::GetReactionTorque(float32 inv_dt) const
{
	return inv_dt * m_impulse.z;
}

float32 RevoluteJoint::GetJointAngle(std::vector<Rigidbody2D>& bodies) const
{
	//return bB->m_sweep.a - bA->m_sweep.a - m_referenceAngle;
	return bodies[m_bodyB].GetAngle() - bodies[m_bodyA].GetAngle() - m_referenceAngle;
}

float32 RevoluteJoint::GetJointSpeed(std::vector<Rigidbody2D>& bodies) const
{
	return bodies[m_bodyB].angularVelocity - bodies[m_bodyA].angularVelocity;
}

bool RevoluteJoint::IsMotorEnabled() const
{
	return m_enableMotor;
}

void RevoluteJoint::EnableMotor(bool flag)
{
	//m_bodyA->SetAwake(true);
	//m_bodyB->SetAwake(true);
	m_enableMotor = flag;
}

float32 RevoluteJoint::GetMotorTorque(float32 inv_dt) const
{
	return inv_dt * m_motorImpulse;
}

void RevoluteJoint::SetMotorSpeed(float32 speed)
{
	//m_bodyA->SetAwake(true);
	//m_bodyB->SetAwake(true);
	m_motorSpeed = speed;
}

void RevoluteJoint::SetMaxMotorTorque(float32 torque)
{
	//m_bodyA->SetAwake(true);
	//m_bodyB->SetAwake(true);
	m_maxMotorTorque = torque;
}

bool RevoluteJoint::IsLimitEnabled() const
{
	return m_enableLimit;
}

void RevoluteJoint::EnableLimit(bool flag)
{
	if (flag != m_enableLimit)
	{
		//m_bodyA->SetAwake(true);
		//m_bodyB->SetAwake(true);
		m_enableLimit = flag;
		m_impulse.z = 0.0f;
	}
}

float32 RevoluteJoint::GetLowerLimit() const
{
	return m_lowerAngle;
}

float32 RevoluteJoint::GetUpperLimit() const
{
	return m_upperAngle;
}

void RevoluteJoint::SetLimits(float32 lower, float32 upper)
{
	assert(lower <= upper);
	
	if (lower != m_lowerAngle || upper != m_upperAngle)
	{
		//m_bodyA->SetAwake(true);
		//m_bodyB->SetAwake(true);
		m_impulse.z = 0.0f;
		m_lowerAngle = lower;
		m_upperAngle = upper;
	}
}

} // namespace phys
