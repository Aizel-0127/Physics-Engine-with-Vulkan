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

#ifndef PHYS_JOINT_H
#define PHYS_JOINT_H

#include "../PhysicsMath.h"
#include "../Rigidbody2D.h"
#include <memory>

namespace phys
{

	class Joint;


	enum JointType
	{
		e_unknownJoint,
		e_revoluteJoint,
		e_prismaticJoint,
		e_distanceJoint,
		e_pulleyJoint,
		e_mouseJoint,
		e_gearJoint,
		e_wheelJoint,
		e_weldJoint,
		e_frictionJoint,
		e_ropeJoint,
		e_motorJoint
	};

	enum LimitState
	{
		e_inactiveLimit,
		e_atLowerLimit,
		e_atUpperLimit,
		e_equalLimits
	};

	struct Jacobian
	{
		Vec2 linear;
		float32 angularA;
		float32 angularB;
	};

	/// A joint edge is used to connect bodies and joints together
	/// in a joint graph where each body is a node and each joint
	/// is an edge. A joint edge belongs to a doubly linked list
	/// maintained in each attached body. Each joint has two joint
	/// nodes, one for each attached body.
	struct JointEdge
	{
		Rigidbody2D* other;			///< provides quick access to the other body attached.
		Joint* joint;			///< the joint
		JointEdge* prev;		///< the previous joint edge in the body's joint list
		JointEdge* next;		///< the next joint edge in the body's joint list
	};

	/// Joint definitions are used to construct joints.
	struct JointDef
	{
		JointDef()
		{
			type = e_unknownJoint;
			userData = NULL;
			bodyA = UINT32_MAX;
			bodyB = UINT32_MAX;
			collideConnected = false;
		}

		/// The joint type is set automatically for concrete joint types.
		JointType type;

		/// Use this to attach application specific data to your joints.
		void* userData;

		/// The first attached body.
		//Rigidbody2D* bodyA;
		uint32 bodyA;

		/// The second attached body.
		//Rigidbody2D* bodyB;
		uint32 bodyB;

		/// Set this flag to true if the attached bodies should collide.
		bool collideConnected;
	};

	/// The base joint class. Joints are used to constraint two bodies together in
	/// various fashions. Some joints also feature limits and motors.
	class Joint
	{
	public:

		/// Get the type of the concrete joint.
		JointType GetType() const;

		/// Get the first body attached to this joint.
		uint32 GetBodyA();
		void SetBodyA(uint32);

		/// Get the second body attached to this joint.
		uint32 GetBodyB();
		void SetBodyB(uint32);

		/// Get the anchor point on bodyA in world coordinates.
		virtual Vec2 GetAnchorA(std::vector<Rigidbody2D>& bodies) const = 0;

		/// Get the anchor point on bodyB in world coordinates.
		virtual Vec2 GetAnchorB(std::vector<Rigidbody2D>& bodies) const = 0;

		/// Get the reaction force on bodyB at the joint anchor in Newtons.
		virtual Vec2 GetReactionForce(float32 inv_dt) const = 0;

		/// Get the reaction torque on bodyB in N*m.
		virtual float32 GetReactionTorque(float32 inv_dt) const = 0;

		/// Get the next joint the world joint list.
		Joint* GetNext();
		const Joint* GetNext() const;

		/// Get the user data pointer.
		void* GetUserData() const;

		/// Set the user data pointer.
		void SetUserData(void* data);

		/// Short-cut function to determine if either body is inactive.
		bool IsActive() const;

		/// Get collide connected.
		/// Note: modifying the collide connect flag won't work correctly because
		/// the flag is only checked when fixture AABBs begin to overlap.
		bool GetCollideConnected() const;


		/// Shift the origin for any points stored in world coordinates.
		virtual void ShiftOrigin(const Vec2& newOrigin) { PHYS_NOT_USED(newOrigin);  }
		static std::unique_ptr<phys::Joint> Create(const JointDef* def);
		static void Destroy(Joint* joint);


		//friend class GearJoint;

		Joint(const JointDef* def);
		virtual ~Joint() {}

		virtual void InitVelocityConstraints(std::vector<Rigidbody2D>& bodies, float dt, float dtRatio, bool warmStarting) = 0;
		virtual void SolveVelocityConstraints(std::vector<Rigidbody2D>& bodies) = 0;

		// This returns true if the position errors are within tolerance.
		virtual bool SolvePositionConstraints(std::vector<Rigidbody2D>& bodies) = 0;
	//protected:
		JointType m_type;
		Joint* m_prev;
		Joint* m_next;
		JointEdge m_edgeA;
		JointEdge m_edgeB;
		uint32 m_bodyA;
		uint32 m_bodyB;

		int32 m_index;

		bool m_islandFlag;
		bool m_collideConnected;

		void* m_userData;
	};

	inline JointType Joint::GetType() const
	{
		return m_type;
	}

	inline uint32 Joint::GetBodyA()
	{
		return m_bodyA;
	}

	inline uint32 Joint::GetBodyB()
	{
		return m_bodyB;
	}
	inline void Joint::SetBodyA(uint32 newBodyA)
	{
		m_bodyA = newBodyA;
	}
	inline void Joint::SetBodyB(uint32 newBodyB)
	{
		m_bodyB = newBodyB;
	}

	inline Joint* Joint::GetNext()
	{
		return m_next;
	}

	inline const Joint* Joint::GetNext() const
	{
		return m_next;
	}

	inline void* Joint::GetUserData() const
	{
		return m_userData;
	}

	inline void Joint::SetUserData(void* data)
	{
		m_userData = data;
	}

	inline bool Joint::GetCollideConnected() const
	{
		return m_collideConnected;
	}

} // namespace phys

#endif // PHYS_JOINT_H
