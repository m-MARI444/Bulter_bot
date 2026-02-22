#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Int32MultiArray, Empty, String, Bool, Int32
import time
import xml.etree.ElementTree as ET
from enum import Enum
from ament_index_python.packages import get_package_share_directory
import os
import sqlite3

# --- Behavior Tree Core ---

class Status(Enum):
    SUCCESS = 1
    FAILURE = 2
    RUNNING = 3

class BTNode:
    def __init__(self, name, node):
        self.name = name
        self.node = node # The ROS 2 node for blackboard/comms
    def tick(self):
        return Status.SUCCESS

# --- Composites ---

class Sequence(BTNode):
    def __init__(self, name, node, children):
        super().__init__(name, node)
        self.children = children
        self.current_child = 0
    def tick(self):
        while self.current_child < len(self.children):
            res = self.children[self.current_child].tick()
            if res == Status.RUNNING:
                return Status.RUNNING
            if res == Status.FAILURE:
                self.current_child = 0 # Reset for next time
                return Status.FAILURE
            self.current_child += 1
        
        self.current_child = 0 # Reset on completion
        return Status.SUCCESS

class Selector(BTNode):
    def __init__(self, name, node, children):
        super().__init__(name, node)
        self.children = children
        self.current_child = 0
    def tick(self):
        while self.current_child < len(self.children):
            res = self.children[self.current_child].tick()
            if res == Status.RUNNING:
                return Status.RUNNING
            if res == Status.SUCCESS:
                self.current_child = 0 # Reset
                return Status.SUCCESS
            self.current_child += 1
        
        self.current_child = 0 # Reset
        return Status.FAILURE

class ReactiveFallback(BTNode):
    def __init__(self, name, node, children):
        super().__init__(name, node)
        self.children = children
    def tick(self):
        # Always tick the highest priority child (Cancel)
        res0 = self.children[0].tick()
        if res0 == Status.SUCCESS:
            return Status.SUCCESS
        
        # If not preempted, tick the main mission
        return self.children[1].tick()

# --- Specialized Interaction Nodes ---

class CancelMonitor(BTNode):
    def tick(self):
        if self.node.blackboard.get('cancel_requested', False):
            self.node.publish_mission_state("ABORTING - Preempted")
            self.node.cancel_nav_pub.publish(String(data="CANCEL"))
            
            # Move on_tray to skipped
            for t in self.node.on_tray_queue:
                self.node.skipped_on_tray.append(t)
                self.node.update_order_status(t, "CANCELLED")
            self.node.on_tray_queue.clear()
            
            # Move pending to cancelled
            for t in self.node.pending_queue:
                self.node.update_order_status(t, "CANCELLED")
            self.node.pending_queue.clear()
            
            self.node.publish_queues()
            self.node.blackboard['cancel_requested'] = False
            return Status.SUCCESS
        return Status.FAILURE

class ConditionHasOrders(BTNode):
    def tick(self):
        return Status.SUCCESS if (self.node.pending_queue or self.node.on_tray_queue or self.node.skipped_on_tray) else Status.FAILURE
        
class ConditionNotIdle(BTNode):
    def tick(self):
        return Status.SUCCESS if self.node.blackboard.get('phase') != 'IDLE' else Status.FAILURE
        
class ConditionNoActiveOrders(BTNode):
    def tick(self):
        # Only allow going home if everything in the DB is complete/cancelled/skipped
        cursor = self.node.db.cursor()
        cursor.execute("SELECT COUNT(*) FROM orders WHERE status IN ('PENDING', 'ON_TRAY')")
        count = cursor.fetchone()[0]
        return Status.SUCCESS if count == 0 else Status.FAILURE

class MoveToPoseAction(BTNode):
    def __init__(self, name, node, location, label):
        super().__init__(name, node)
        self.loc, self.label = location, label
        self.goal_sent = False
        self.goal_time = 0.0

    def tick(self):
        target = self.loc
        if target == 'current_table':
            if not self.node.on_tray_queue: return Status.FAILURE
            # Instantly bypass cooldowns if the user cancelled this active table
            if self.node.blackboard.get('active_table_cancelled', False):
                self.goal_sent = False
                if hasattr(self, 'fail_cooldown'): delattr(self, 'fail_cooldown')
                return Status.FAILURE
                
            target = f"table{self.node.on_tray_queue[0]}"
        
        if not self.goal_sent:
            self.node.publish_mission_state(f"NAVIGATING - To {self.label if target != 'current_table' else 'Table '+str(self.node.on_tray_queue[0])}")
            self.goal_time = time.time()
            self.node.send_goal(target)
            self.goal_sent = True
            self.node.nav_status = 'STARTING' # Clear any stale status
            return Status.RUNNING
        
        status = self.node.nav_status
        if status == 'SUCCESS':
            if time.time() - self.goal_time < 0.5:
                # Impossible to reach destination in <0.5s. Ignore this stale message.
                return Status.RUNNING
            self.goal_sent = False
            self.node.nav_status = 'IDLE' # Consume the SUCCESS so it doesn't bleed into the next navigation sequence
            return Status.SUCCESS
        if status == 'RUNNING' or status == 'STARTING':
            return Status.RUNNING
        
        # If it failed (ABORTED/CANCELLED)
        if hasattr(self, 'fail_cooldown') and time.time() - getattr(self, 'fail_cooldown') < 2.0:
            return Status.RUNNING # Brief cooldown to prevent log spam
        elif not hasattr(self, 'fail_cooldown'):
            self.fail_cooldown = time.time()
            self.node.publish_mission_state(f"ERROR - Nav to {self.label} failed.")
            return Status.RUNNING

        delattr(self, 'fail_cooldown')
        self.goal_sent = False
        return Status.FAILURE

class WaitInteraction(BTNode):
    def __init__(self, name, node, label, timeout):
        super().__init__(name, node)
        self.label, self.timeout = label, timeout
        self.start_time = None

    def tick(self):
        is_kitchen = (self.label == "Kitchen")
        
        # Preempt if waiting at a table that gets cancelled
        if not is_kitchen and self.node.blackboard.get('active_table_cancelled', False):
            self.start_time = None
            # Do NOT reset active_table_cancelled here; let TableIterator handle it after failing
            return Status.FAILURE

        if self.start_time is None:
            self.start_time = time.time()
                
        confirmed = self.node.kitchen_confirmed if is_kitchen else self.node.table_confirmed
        
        if confirmed:
            self.start_time = None
            if is_kitchen:
                self.node.kitchen_confirmed = False
            else:
                self.node.table_confirmed = False
            return Status.SUCCESS
            
        if time.time() - self.start_time > self.timeout:
            self.start_time = None
            return Status.FAILURE
            
        disp_label = "Kitchen" if is_kitchen else (f"Table {self.node.on_tray_queue[0]}" if self.node.on_tray_queue else "Table")
        self.node.publish_mission_state(f"INTERACTION - At {disp_label}")
        return Status.RUNNING

class SetPhase(BTNode):
    def __init__(self, name, node, phase):
        super().__init__(name, node)
        self.phase = phase
    def tick(self):
        self.node.blackboard['phase'] = self.phase
        return Status.SUCCESS

class ProcessQueue(BTNode):
    def __init__(self, name, node, mode):
        super().__init__(name, node)
        self.mode = mode
    def tick(self):
        if self.mode == 'KITCHEN_PICKUP':
            for t in self.node.pending_queue:
                if t not in self.node.on_tray_queue:
                    self.node.on_tray_queue.append(t)
                    self.node.update_order_status(t, "ON_TRAY")
            self.node.pending_queue.clear()
        elif self.mode == 'MARK_TABLE_SKIPPED':
            if self.node.on_tray_queue:
                t = self.node.on_tray_queue.pop(0)
                self.node.skipped_on_tray.append(t)
                self.node.update_order_status(t, "SKIPPED")
        elif self.mode == 'CLEAR_PENDING':
            for t in self.node.pending_queue:
                self.node.update_order_status(t, "CANCELLED")
            self.node.pending_queue.clear()
        self.node.publish_queues()
        return Status.SUCCESS

class TableIterator(BTNode):
    def __init__(self, name, node, child):
        super().__init__(name, node)
        self.child = child # Expects a sequence
    def tick(self):
        if not self.node.on_tray_queue:
            return Status.SUCCESS
        
        # Snapshot the current table
        current_table = self.node.on_tray_queue[0]
        
        res = self.child.tick()
        
        if res == Status.FAILURE:
            # If the entire table sequence failed (e.g. Nav Error or wait timeout/cancel)
            if self.node.on_tray_queue and self.node.on_tray_queue[0] == current_table:
                table = self.node.on_tray_queue.pop(0)
                self.node.skipped_on_tray.append(table)
                # If it was explicitly cancelled, DB was already updated to CANCELLED. Otherwise, mark SKIPPED.
                if not self.node.blackboard.get('active_table_cancelled'):
                    self.node.update_order_status(table, "SKIPPED")
                self.node.publish_mission_state(f"ERROR - Skipping Table {table} due to failure.")
            self.node.blackboard['active_table_cancelled'] = False # Reset flag
            self.node.publish_queues()
            return Status.RUNNING
        elif res == Status.SUCCESS:
            # Delivery success
            if self.node.on_tray_queue and self.node.on_tray_queue[0] == current_table:
                table = self.node.on_tray_queue.pop(0)
                self.node.update_order_status(table, "COMPLETED")
                self.node.publish_queues()
            self.node.blackboard['active_table_cancelled'] = False # Reset flag
            return Status.RUNNING
            
        return Status.RUNNING

class ConditionNoSkipped(BTNode):
    def tick(self):
        return Status.SUCCESS if not self.node.skipped_on_tray else Status.FAILURE

class ClearMission(BTNode):
    def tick(self):
        self.node.pending_queue.clear()
        self.node.on_tray_queue.clear()
        self.node.skipped_on_tray.clear()
        self.node.nav_status = 'IDLE'
        self.node.blackboard['phase'] = 'IDLE'
        self.node.kitchen_confirmed = False
        self.node.table_confirmed = False
        self.node.blackboard['active_table_cancelled'] = False
        self.node.publish_queues()
        self.node.publish_mission_state("IDLE - Waiting for Orders")
        return Status.SUCCESS

# --- Main BT Node & XML Interpreter ---

class ButlerMissionBT(Node):
    def __init__(self):
        super().__init__('butler_mission_bt')
        
        # ROS
        self.state_pub = self.create_publisher(String, '/butler/mission_state', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/butler/goal_request', 10)
        self.cancel_nav_pub = self.create_publisher(String, '/butler/goal_cancel', 10)
        self.queue_pub = self.create_publisher(Int32MultiArray, '/butler/queue', 10)
        self.on_tray_pub = self.create_publisher(Int32MultiArray, '/butler/picked_queue', 10)
        
        self.create_subscription(Int32MultiArray, '/butler/order', self.order_cb, 10)
        self.create_subscription(Empty, '/butler/cancel', self.cancel_cb, 10)
        self.create_subscription(Bool, '/butler/kitchen_confirmation', self.kitchen_confirm_cb, 10)
        self.create_subscription(Bool, '/butler/table_confirmation', self.table_confirm_cb, 10)
        self.create_subscription(Int32, '/butler/cancel_table', self.cancel_table_cb, 10)
        self.create_subscription(String, '/butler/goal_status', self.nav_status_cb, 10)
        
        # State
        self.pending_queue, self.on_tray_queue, self.skipped_on_tray = [], [], []
        self.nav_status = 'IDLE'
        self.kitchen_confirmed = False
        self.table_confirmed = False
        self.blackboard = {'cancel_requested': False, 'phase': 'IDLE', 'active_table_cancelled': False}
        
        self.init_db()
        self.load_waypoints()
        self.tree = self.parse_xml_tree()
        
        self.timer = self.create_timer(0.2, self.tick_tree)
        self.get_logger().info('XML Behavior Tree Interpreter Started.')

    def init_db(self):
        db_path = os.path.join(get_package_share_directory('butler_bot_mission'), 'params', 'orders.db')
        os.makedirs(os.path.dirname(db_path), exist_ok=True)
        self.db = sqlite3.connect(db_path)
        self.db.execute("CREATE TABLE IF NOT EXISTS orders (id INTEGER PRIMARY KEY AUTOINCREMENT, table_id INTEGER, status TEXT, timestamp DATETIME DEFAULT CURRENT_TIMESTAMP)")
        # Clear out old hanging orders on startup
        self.db.execute("UPDATE orders SET status = 'CANCELLED' WHERE status IN ('PENDING', 'ON_TRAY')")
        self.db.commit()
    
    def update_order_status(self, table_id, status):
        self.db.execute("UPDATE orders SET status = ? WHERE table_id = ? AND status IN ('PENDING', 'ON_TRAY', 'SKIPPED')", (status, table_id))
        self.db.commit()

    def load_waypoints(self):
        self.declare_parameters(namespace='', parameters=[
            ('waypoints.home', [-9.975, -1.444, 0.0]),
            ('waypoints.kitchen', [-13.38, 4.23, 0.0]),
            ('waypoints.table1', [-8.89, -3.20, 0.0]),
            ('waypoints.table2', [-8.79, -6.81, 0.0]),
            ('waypoints.table3', [-11.88, -5.93, 0.0]),
        ])
        self.waypoints = {k: self.get_parameter(f'waypoints.{k}').value for k in ['home', 'kitchen', 'table1', 'table2', 'table3']}

    def parse_xml_tree(self):
        xml_path = os.path.join(get_package_share_directory('butler_bot_mission'), 'config', 'butler_mission.xml')
        tree = ET.parse(xml_path)
        root_xml = tree.find(".//BehaviorTree/ReactiveFallback")
        return self.build_node(root_xml)

    def build_node(self, elem):
        tag = elem.tag
        name = elem.get('name', tag)
        
        if tag == "ReactiveFallback": return ReactiveFallback(name, self, [self.build_node(c) for c in elem])
        if tag == "Sequence": return Sequence(name, self, [self.build_node(c) for c in elem])
        if tag == "Selector" or tag == "Fallback": return Selector(name, self, [self.build_node(c) for c in elem])
        if tag == "CancelMonitor" or tag == "CancelMission": return CancelMonitor(name, self)
        if tag == "ConditionHasOrders" or tag == "HasOrders": return ConditionHasOrders(name, self)
        if tag == "SetPhase": return SetPhase(name, self, elem.get('phase'))
        if tag == "RequestNavTo" or tag == "MoveTo": 
            return MoveToPoseAction(name, self, elem.get('location'), elem.get('label'))
        if tag == "WaitNavResult": 
            return BTNode(name, self) # Now handled by MoveTo
        if tag == "WaitInteraction": return WaitInteraction(name, self, elem.get('label'), float(elem.get('timeout', 10.0)))
        if tag == "ProcessQueue": return ProcessQueue(name, self, elem.get('mode'))
        if tag == "TableIterator" or tag == "WhileDoElse": return TableIterator(name, self, self.build_node(elem[0]) if len(elem) > 0 else None)
        if tag == "ConditionNoSkipped": return ConditionNoSkipped(name, self)
        if tag == "ConditionNoActiveOrders": return ConditionNoActiveOrders(name, self)
        if tag == "ConditionNotIdle": return ConditionNotIdle(name, self)
        if tag == "ClearMission": return ClearMission(name, self)
        
        # If it's a known success/fail or dummy
        if tag == "Success": return BTNode(name, self) 
        
        return BTNode(name, self) # Fallback

    def tick_tree(self):
        if not self.pending_queue and not self.on_tray_queue and not self.skipped_on_tray:
            if self.blackboard.get('phase') == 'IDLE':
                self.publish_mission_state("IDLE - System Ready")
                return
        self.tree.tick()

    def order_cb(self, m): 
        for t in m.data:
            if t not in self.pending_queue and t not in self.on_tray_queue:
                self.pending_queue.append(t)
                self.db.execute("INSERT INTO orders (table_id, status) VALUES (?, 'PENDING')", (t,))
        self.db.commit()
        self.publish_queues()
        
    def cancel_cb(self, m): self.blackboard['cancel_requested'] = True
    def kitchen_confirm_cb(self, m): self.kitchen_confirmed = m.data
    def table_confirm_cb(self, m): self.table_confirmed = m.data
    
    def cancel_table_cb(self, m):
        t = m.data
        if t in self.pending_queue:
            self.pending_queue.remove(t)
            self.update_order_status(t, "CANCELLED")
            self.publish_queues()
        elif t in self.on_tray_queue:
            if t == self.on_tray_queue[0] and self.blackboard.get('phase') == 'DELIVERING':
                self.blackboard['active_table_cancelled'] = True
                self.update_order_status(t, "CANCELLED")
                self.cancel_nav_pub.publish(String(data="CANCEL"))
            else:
                self.on_tray_queue.remove(t)
                self.skipped_on_tray.append(t)
                self.update_order_status(t, "CANCELLED")
            self.publish_queues()

    def nav_status_cb(self, m): self.nav_status = m.data
    def send_goal(self, wp):
        c = self.waypoints.get(wp, self.waypoints['home'])
        p = PoseStamped()
        p.header.frame_id, p.header.stamp = 'map', self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y, p.pose.orientation.w = c[0], c[1], 1.0
        self.goal_pub.publish(p)
    def publish_mission_state(self, s): self.state_pub.publish(String(data=s))
    def publish_queues(self):
        self.queue_pub.publish(Int32MultiArray(data=self.pending_queue))
        self.on_tray_pub.publish(Int32MultiArray(data=self.on_tray_queue))

def main(args=None):
    rclpy.init(args=args)
    node = ButlerMissionBT(); rclpy.spin(node)
    node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
