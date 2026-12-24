#!/usr/bin/env python3
# coding:utf-8
import testt

if __name__ == "__main__":
    try:
        testt.pt()
    except Exception as e:
        print(str(e.args))
