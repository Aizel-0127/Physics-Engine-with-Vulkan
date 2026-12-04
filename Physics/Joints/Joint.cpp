/*
* Copyright (c) 2006-2007 Erin Catto http://www.box2d.org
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

#include "Joint.h"
#include "DistanceJoint.h"
//#include <Box2D/Dynamics/Joints/WheelJoint.hpp>
#include "MouseJoint.h"
#include "RevoluteJoint.h"
//#include <Box2D/Dynamics/Joints/PrismaticJoint.hpp>
//#include <Box2D/Dynamics/Joints/PulleyJoint.hpp>
//#include <Box2D/Dynamics/Joints/GearJoint.hpp>
#include "WeldJoint.h"
#include "FrictionJoint.h"
//#include <Box2D/Dynamics/Joints/RopeJoint.hpp>
//#include <Box2D/Dynamics/Joints/MotorJoint.hpp>
//#include "../../PhysicsWorld.h"

#include <new>


namespace phys
{

std::unique_ptr<phys::Joint> Joint::Create(const JointDef* def)
{

	switch (def->type)
	{
	case e_distanceJoint:
		{
			return std::unique_ptr<phys::Joint>(
				new phys::DistanceJoint(static_cast<const phys::DistanceJointDef*>(def))
				);
		}
		break;

	case e_mouseJoint:
		{
		return std::unique_ptr<phys::Joint>(
			new phys::MouseJoint(static_cast<const phys::MouseJointDef*>(def))
			);
		}
		break;

	//case e_prismaticJoint:
	//	{
	//		joint = new PrismaticJoint(static_cast<const PrismaticJointDef*>(def));
	//	}
	//	break;

	case e_revoluteJoint:
		{
		return std::unique_ptr<phys::Joint>(
			new phys::RevoluteJoint(static_cast<const phys::RevoluteJointDef*>(def))
			);
		}
		break;

	//case e_pulleyJoint:
	//	{
	//		joint = new PulleyJoint(static_cast<const PulleyJointDef*>(def));
	//	}
	//	break;

	//case e_gearJoint:
	//	{
	//		joint = new GearJoint(static_cast<const GearJointDef*>(def));
	//	}
	//	break;

	//case e_wheelJoint:
	//	{
	//		joint = new WheelJoint(static_cast<const WheelJointDef*>(def));
	//	}
	//	break;

	case e_weldJoint:
		{
		return std::unique_ptr<phys::Joint>(
			new phys::WeldJoint(static_cast<const phys::WeldJointDef*>(def))
		);
		}
		break;
        
	case e_frictionJoint:
		{
		return std::unique_ptr<phys::Joint>(
			new phys::FrictionJoint(static_cast<const phys::FrictionJointDef*>(def))
		);
		}
		break;

	//case e_ropeJoint:
	//	{
	//		joint = new RopeJoint(static_cast<const RopeJointDef*>(def));
	//	}
	//	break;

	//case e_motorJoint:
	//	{
	//		joint = new MotorJoint(static_cast<const MotorJointDef*>(def));
	//	}
	//	break;

	default:
		assert(false);
		break;
	}

	return nullptr;
}

void Joint::Destroy(Joint* joint)
{
	delete joint;
}

Joint::Joint(const JointDef* def)
{
	assert(def->bodyA != def->bodyB);

	m_type = def->type;
	m_prev = NULL;
	m_next = NULL;
	m_bodyA = def->bodyA;
	m_bodyB = def->bodyB;
	m_index = 0;
	m_collideConnected = def->collideConnected;
	m_islandFlag = false;
	m_userData = def->userData;

	m_edgeA.joint = NULL;
	m_edgeA.other = NULL;
	m_edgeA.prev = NULL;
	m_edgeA.next = NULL;

	m_edgeB.joint = NULL;
	m_edgeB.other = NULL;
	m_edgeB.prev = NULL;
	m_edgeB.next = NULL;
}

bool Joint::IsActive() const {
	if (m_bodyA == UINT32_MAX || m_bodyB == UINT32_MAX) return false;
	// Если оба тела статические, джойнт не имеет смысла
	/*if (m_bodyA->type == BodyType::Static && m_bodyB->type == BodyType::Static) {
		return false;
	}*/
	return true;
}

} // namespace b2
