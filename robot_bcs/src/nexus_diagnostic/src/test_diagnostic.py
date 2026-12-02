from diagnostic import Diagnostics, print_logic, pause_logic
import rospy
import rostest
import unittest
import sys

class DiagnosticTest(unittest.TestCase) :
    def test_diagnostics_monitor(self) : 
        rospy.init_node("test_diagnostics")
        conditions = {}
        test_topics = [
            {
                "name" : "topic_true",
                "condition" : "",
                "threshold" : 5,
                "timer": 0,
                "monitor" :  True,
            },
            {
                "name" : "topic_false",
                "condition" : "",
                "threshold" : 5 ,
                "timer": 0,
                "monitor" :  False,
            },
        ] 
        diag = Diagnostics(conditions, test_topics) 
        res, _ = diag.validate_hz()
        self.assertTrue(len(res) == 1)
        self.assertTrue(res[0] == 'topic_true')
        rospy.sleep(1)
        res, _ = diag.validate_hz()
        self.assertTrue(len(res) == 1)
        self.assertTrue(res[0] == 'topic_true')

    def test_diagnostics_rate(self) : 
        rospy.init_node("test_diagnostics")
        conditions = {}
        test_topics = [
            {
                "name" : "topic_minus_1",
                "condition" : "",
                "threshold" : -1,
                "timer": 0,
                "monitor" :  True,
            },
            {
                "name" : "topic_0",
                "condition" : "",
                "threshold" : 0 ,
                "timer": 0,
                "monitor" :  True,
            },
            {
                "name" : "topic_1",
                "condition" : "",
                "threshold" : 1 ,
                "timer": 0,
                "monitor" :  True,
            },
        ] 
        diag = Diagnostics(conditions, test_topics)
        res, _ = diag.validate_hz()
        self.assertTrue(len(res) == 1)
        self.assertTrue(res[0] == 'topic_1')
        rospy.sleep(1)
        res, _ = diag.validate_hz()
        self.assertTrue(len(res) == 1)
        self.assertTrue(res[0] == 'topic_1')


    def test_diagnostics_timer(self) : 
        rospy.init_node("test_diagnostics")
        conditions = {}
        test_topics = [
            {
                "name" : "topic_0",
                "condition" : "",
                "threshold" : 5 ,
                "timer": 0,
                "monitor" :  True,
            },
            {
                "name" : "topic_1",
                "condition" : "",
                "threshold" : 5 ,
                "timer": 1,
                "monitor" :  True,
            },
            {
                "name" : "topic_2",
                "condition" : "",
                "threshold" : 5 ,
                "timer": 2,
                "monitor" :  True,
            }
        ] 
        diag = Diagnostics(conditions, test_topics)
        res, _ = diag.validate_hz()
        self.assertTrue(len(res) == 1)
        self.assertTrue(res == ["topic_0"])
        rospy.sleep(1)
        res, _ = diag.validate_hz()
        self.assertTrue(len(res) == 2)
        self.assertTrue(res == ["topic_0", "topic_1"])
        rospy.sleep(1)
        res, _ = diag.validate_hz()
        self.assertTrue(len(res) == 3)
        self.assertTrue(res == ["topic_0", "topic_1","topic_2"])

    def test_diagnostics_conditions(self) : 
        rospy.init_node("test_diagnostics")
        conditions = {"trigger_true": True, "trigger_false": False}
        test_topics = [
            {
                "name" : "topic_false",
                "condition" : "trigger_false",
                "threshold" : 5 ,
                "timer": 0,
                "monitor" :  True,
            },
            {
                "name" : "topic_true",
                "condition" : "trigger_true",
                "threshold" : 5 ,
                "timer": 0,
                "monitor" :  True,
            }
        ] 
        diag = Diagnostics(conditions, test_topics)
        res, _ = diag.validate_hz()
        self.assertTrue(len(res) == 1)
        self.assertTrue(res[0] == "topic_true")


    def test_pause_logic(self):
        class PauseValidation:
            def __init__(self) -> None:
                self.reset()
            def reset(self):
                self.execute = False
                self.result = False 

        validation = PauseValidation()
        def pause_action(msg) :
            validation.execute = True
            validation.result = msg
            return msg

        res = pause_logic([],False,pause_action)
        self.assertTrue(validation.execute == False)
        self.assertTrue(res == False)
        validation.reset()

        res = pause_logic(["topic"],False,pause_action)
        self.assertTrue(validation.execute == True)
        self.assertTrue(validation.result == True)
        validation.reset()

        res = pause_logic([],True,pause_action)
        self.assertTrue(validation.execute == True)
        self.assertTrue(validation.result == False)
        self.assertTrue(res == False)
        validation.reset()

        res = pause_logic(["topic"],True,pause_action)
        self.assertTrue(validation.execute == False)
        self.assertTrue(res == True)
        validation.reset()

    def test_print_logic(self):
        class PrintValidation:
            def __init__(self) -> None:
                self.reset()
            def reset(self):
                self.execute = False
                self.result = ""

        validation = PrintValidation()
        def print_action(msg) :
            validation.execute = True
            validation.result = msg

        def msg(l) :
            message = ""
            message += "\nPause Sources:\n----------\n"
            for source in l:
                message += f"- {source} : 1\n"
            return message

        print_logic([], [], [], print_action)
        self.assertTrue(validation.execute == False)
        validation.reset()

        print_logic([], ["topic"], [1], print_action)
        self.assertTrue(validation.execute == True)
        self.assertTrue(validation.result == msg(["topic"]))
        validation.reset()

        print_logic(["topic"], ["topic2","topic3"], [1,1], print_action)
        self.assertTrue(validation.execute == True)
        self.assertTrue(validation.result == msg(["topic2","topic3"]))
        validation.reset()

        print_logic(["topic"], ["topic"], [1], print_action)
        self.assertTrue(validation.execute == False)
        validation.reset()

        print_logic(["topic2", "topic4"], ["topic2","topic3"], [1,1], print_action)
        self.assertTrue(validation.execute == True)
        self.assertTrue(validation.result == msg(["topic2","topic3"]))
        validation.reset()

        print_logic(["topic2","topic3" ,"topic4"], ["topic2","topic3"], [1,1], print_action)
        self.assertTrue(validation.execute == True)
        self.assertTrue(validation.result == msg(["topic2","topic3"]))
        validation.reset()

        print_logic(["topic2","topic3" ,"topic4"], ["topic3"], [1], print_action)
        self.assertTrue(validation.execute == True)
        self.assertTrue(validation.result == msg(["topic3"]))
        validation.reset()

        print_logic(["topic2","topic3" ,"topic4"], [], [], print_action)
        self.assertTrue(validation.execute == True)
        self.assertTrue(validation.result == msg([]))
        validation.reset()

if __name__ == "__main__":
    rostest.rosrun("nexus_diagnostic", "diagnostic_unittest", DiagnosticTest, sys.argv)
