#!/usr/bin/env python3

class Speak:
    def __init__(self,node,show_log):
        self.node = node
        self.show_log = show_log
        show_log("音声系システムスタート")