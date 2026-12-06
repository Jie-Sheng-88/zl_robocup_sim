import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation as R

def parse_rpy(rpy_str):
    """Parse an RPY string into a NumPy array"""
    if rpy_str is None:
        return np.zeros(3)
    return np.array([float(x) for x in rpy_str.split()])

def parse_xyz(xyz_str):
    """Parse an XYZ string into a NumPy array"""
    if xyz_str is None:
        return np.zeros(3)
    return np.array([float(x) for x in xyz_str.split()])

def format_rpy(rpy):
    """Format an RPY array as a string"""
    return " ".join([f"{x:.6f}" for x in rpy])

def format_xyz(xyz):
    """Format an XYZ array as a string"""
    return " ".join([f"{x:.6f}" for x in xyz])

def rotation_matrix_from_rpy(rpy):
    """Create a rotation matrix from RPY"""
    r, p, y = rpy
    Rx = np.array([[1, 0, 0],
                   [0, np.cos(r), -np.sin(r)],
                   [0, np.sin(r), np.cos(r)]])
    
    Ry = np.array([[np.cos(p), 0, np.sin(p)],
                   [0, 1, 0],
                   [-np.sin(p), 0, np.cos(p)]])
    
    Rz = np.array([[np.cos(y), -np.sin(y), 0],
                   [np.sin(y), np.cos(y), 0],
                   [0, 0, 1]])
    
    return Rz @ Ry @ Rx

def rpy_from_rotation_matrix(rot_matrix):
    """Get RPY from a rotation matrix"""
    theta_z = np.arctan2(rot_matrix[1, 0], rot_matrix[0, 0])
    theta_y = np.arctan2(-1 * rot_matrix[2, 0], np.sqrt(rot_matrix[2, 1] * rot_matrix[2, 1] + rot_matrix[2, 2] * rot_matrix[2, 2]))
    theta_x = np.arctan2(rot_matrix[2, 1], rot_matrix[2, 2])
    return [theta_x, theta_y, theta_z]

def transform_inertia_tensor(inertia, rotation):
    """Transform the inertia tensor"""
    # Inertia tensor transform formula: I_new = R * I_old * R^T
    return rotation @ inertia @ rotation.T

def parse_inertia(inertia_elem):
    """Parse the inertia tensor elements"""
    return np.array([
        [float(inertia_elem.get('ixx', 0)), float(inertia_elem.get('ixy', 0)), float(inertia_elem.get('ixz', 0))],
        [float(inertia_elem.get('ixy', 0)), float(inertia_elem.get('iyy', 0)), float(inertia_elem.get('iyz', 0))],
        [float(inertia_elem.get('ixz', 0)), float(inertia_elem.get('iyz', 0)), float(inertia_elem.get('izz', 0))]
    ])

def format_inertia(inertia):
    """Format the inertia tensor as XML attributes"""
    return {
        'ixx': f"{inertia[0, 0]:.6g}",
        'ixy': f"{inertia[0, 1]:.6g}",
        'ixz': f"{inertia[0, 2]:.6g}",
        'iyy': f"{inertia[1, 1]:.6g}",
        'iyz': f"{inertia[1, 2]:.6g}",
        'izz': f"{inertia[2, 2]:.6g}"
    }

def process_urdf(input_file, output_file):
    """Process the URDF file: zero out joint RPY while keeping world-frame properties unchanged"""
    # Parse the URDF file
    tree = ET.parse(input_file)
    root = tree.getroot()
    
    # Build a mapping from link name to element
    links = {link.get('name'): link for link in root.findall('link')}
    
    # Build a mapping from joint name to element
    joints = {joint.get('name'): joint for joint in root.findall('joint')}
    
    # Build the parent-child relationship mapping
    parent_map = {}
    children_map = {}  # new: build the child link mapping
    for joint in joints.values():
        parent = joint.find('parent').get('link')
        child = joint.find('child').get('link')
        parent_map[child] = (parent, joint.get('name'))
        
        # new: build the child link mapping
        if parent not in children_map:
            children_map[parent] = []
        children_map[parent].append((child, joint.get('name')))
    
    # Process joints in hierarchical order (from root to leaves)
    processed_joints = set()
    
    # Find the root links (links without a parent joint)
    all_children = set(parent_map.keys())
    all_parents = set(parent for parent, _ in parent_map.values())
    root_links = all_parents - all_children
    
    # Process links recursively
    def process_link(link_name):
        print(f"Start process {link_name}")
        
        # Process all child links of the current link
        if link_name in children_map:
            for child_link, joint_name in children_map[link_name]:
                # If this joint has already been processed, skip it
                if joint_name in processed_joints:
                    print(f"Joint {joint_name} already processed, skip.")
                    # Continue with the child link
                    process_link(child_link)
                    continue
                    
                # Get the joint element
                joint = joints[joint_name]
                
                # Get the joint origin
                origin_elem = joint.find('origin')
                if origin_elem is None:
                    origin_elem = ET.SubElement(joint, 'origin')
                    origin_elem.set('xyz', '0 0 0')
                    origin_elem.set('rpy', '0 0 0')
                
                # Get the current RPY
                current_rpy = parse_rpy(origin_elem.get('rpy'))
                
                # If RPY is already zero, skip
                if np.allclose(current_rpy, 0):
                    processed_joints.add(joint_name)
                    print(f"Joint {joint_name} RPY already 0, skip.")
                    # Continue with the child link
                    process_link(child_link)
                    continue
                    
                print(f"Processing joint {joint_name} with RPY {current_rpy}")
                
                # Get the axis vector
                axis_elem = joint.find('axis')
                if axis_elem is None:
                    axis_elem = ET.SubElement(joint, 'axis')
                    axis_elem.set('xyz', '0 0 1')
                
                current_axis = parse_xyz(axis_elem.get('xyz'))
                
                # Compute the rotation matrix
                rot_matrix = rotation_matrix_from_rpy(current_rpy)
                
                # Update the axis vector
                new_axis = rot_matrix @ current_axis
                axis_elem.set('xyz', format_xyz(new_axis))
                
                # Set the joint RPY to zero
                origin_elem.set('rpy', '0 0 0')
                
                # Get the child link
                child_link_elem = links[child_link]
                
                # Process inertial properties
                inertial_elem = child_link_elem.find('inertial')
                if inertial_elem is not None:
                    origin_inertial = inertial_elem.find('origin')
                    if origin_inertial is None:
                        origin_inertial = ET.SubElement(inertial_elem, 'origin')
                        origin_inertial.set('xyz', '0 0 0')
                        origin_inertial.set('rpy', '0 0 0')
                    
                    # Transform the inertial origin
                    current_xyz = parse_xyz(origin_inertial.get('xyz'))
                    new_xyz = rot_matrix @ current_xyz
                    origin_inertial.set('xyz', format_xyz(new_xyz))
                    
                    # Transform the inertial rotation
                    current_rpy_inertial = parse_rpy(origin_inertial.get('rpy'))
                    combined_rot = rot_matrix @ rotation_matrix_from_rpy(current_rpy_inertial)
                    new_rpy_inertial = rpy_from_rotation_matrix(combined_rot)
                    origin_inertial.set('rpy', format_rpy(new_rpy_inertial))
                    
                    # Transform the inertia tensor
                    inertia_elem = inertial_elem.find('inertia')
                    if inertia_elem is not None:
                        inertia_tensor = parse_inertia(inertia_elem)
                        new_inertia = transform_inertia_tensor(inertia_tensor, rot_matrix)
                        inertia_attrs = format_inertia(new_inertia)
                        for key, value in inertia_attrs.items():
                            inertia_elem.set(key, value)
                
                # Process visual properties
                visual_elems = child_link_elem.findall('visual')
                for visual_elem in visual_elems:
                    origin_visual = visual_elem.find('origin')
                    if origin_visual is None:
                        origin_visual = ET.SubElement(visual_elem, 'origin')
                        origin_visual.set('xyz', '0 0 0')
                        origin_visual.set('rpy', '0 0 0')
                    
                    # Transform the visual origin
                    current_xyz = parse_xyz(origin_visual.get('xyz'))
                    new_xyz = rot_matrix @ current_xyz
                    origin_visual.set('xyz', format_xyz(new_xyz))
                    
                    # Transform the visual rotation
                    current_rpy_visual = parse_rpy(origin_visual.get('rpy'))
                    combined_rot = rot_matrix @ rotation_matrix_from_rpy(current_rpy_visual)
                    new_rpy_visual = rpy_from_rotation_matrix(combined_rot)
                    origin_visual.set('rpy', format_rpy(new_rpy_visual))
                
                # Process collision properties
                collision_elems = child_link_elem.findall('collision')
                for collision_elem in collision_elems:
                    origin_collision = collision_elem.find('origin')
                    if origin_collision is None:
                        origin_collision = ET.SubElement(collision_elem, 'origin')
                        origin_collision.set('xyz', '0 0 0')
                        origin_collision.set('rpy', '0 0 0')
                    
                    # Transform the collision origin
                    current_xyz = parse_xyz(origin_collision.get('xyz'))
                    new_xyz = rot_matrix @ current_xyz
                    origin_collision.set('xyz', format_xyz(new_xyz))
                    
                    # Transform the collision rotation
                    current_rpy_collision = parse_rpy(origin_collision.get('rpy'))
                    combined_rot = rot_matrix @ rotation_matrix_from_rpy(current_rpy_collision)
                    new_rpy_collision = rpy_from_rotation_matrix(combined_rot)
                    origin_collision.set('rpy', format_rpy(new_rpy_collision))
                
                # Process the origins of subsequent joints
                if child_link in children_map:
                    for grandchild_link, grandchild_joint_name in children_map[child_link]:
                        print("Handle grandchild_link joint origin.")
                        grandchild_joint = joints[grandchild_joint_name]
                        grandchild_origin = grandchild_joint.find('origin')
                        if grandchild_origin is None:
                            grandchild_origin = ET.SubElement(grandchild_joint, 'origin')
                            grandchild_origin.set('xyz', '0 0 0')
                            grandchild_origin.set('rpy', '0 0 0')
                        
                        # Transform the origin of the subsequent joint
                        current_grandchild_xyz = parse_xyz(grandchild_origin.get('xyz'))
                        new_grandchild_xyz = rot_matrix @ current_grandchild_xyz
                        grandchild_origin.set('xyz', format_xyz(new_grandchild_xyz))
                        
                        current_grandchild_rpy = parse_rpy(grandchild_origin.get('rpy'))
                        combined_grandchild_rot = rot_matrix @ rotation_matrix_from_rpy(current_grandchild_rpy)
                        new_grandchild_rpy = rpy_from_rotation_matrix(combined_grandchild_rot)
                        grandchild_origin.set('rpy', format_rpy(new_grandchild_rpy))
                
                # Mark as processed
                processed_joints.add(joint_name)
                
                # Process child links recursively
                process_link(child_link)
    
    # Process all root links
    for root_link in root_links:
        process_link(root_link)
    
    # Save the modified URDF
    tree.write(output_file, encoding='utf-8', xml_declaration=True)
    print(f"Processed URDF saved to {output_file}")

if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(description='Process URDF to zero joint RPY while maintaining world properties')
    parser.add_argument('input', help='Input URDF file')
    parser.add_argument('output', help='Output URDF file')
    
    args = parser.parse_args()
    
    process_urdf(args.input, args.output)