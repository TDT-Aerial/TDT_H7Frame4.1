#ifndef _LINE_H
#define _LINE_H

#include "board.h"

template <typename T>
class Node
{
public:
	T m_value;
	Node<T>* m_next;
	Node(T value) { m_value = value; m_next = NULL; }
	void append(Node<T>* new_node) { m_next = new_node; }
};

template <typename T>
class Line
{
public:
	Node<T>* m_start;
	Node<T>* m_end;
public:
	Node<T>* m_now;
	uint32_t length;
	Line()
	{
		length = 0;
		m_start = NULL;
		m_end = NULL;
	}
	~Line()
	{
		if (m_start == NULL) return;
		Node<T>* ptr = m_start;
		while (ptr->m_next != NULL)
		{
			Node<T>* del_ptr = ptr;
			ptr = ptr->m_next;
			delete del_ptr;
		}
		delete ptr;
	}
	void append(T value)
	{
		Node<T>* new_node = new Node<T>(value);
		if (m_end == NULL)
		{
			m_start = new_node;
			m_end = new_node;
		}
		else
		{
			m_end->append(new_node);
			m_end = new_node;
		}
		length++;
	}
	void insert(uint32_t index, T value)
	{
		Node<T>* new_node = new Node<T>(value);
		Node<T>* ptr = m_start;
		if (index == 0)
		{
			new_node->append(m_start);
			m_start = new_node;
			length++;
		}
		else if (index < length)
		{
			for (uint32_t a = 0; a < index - 1; a++)
			{
				if (ptr->m_next != NULL) ptr = ptr->m_next;
				else return;
			}
			new_node->append(ptr->m_next);
			ptr->append(new_node);
			length++;
		}
		else append(value);
	}
	T* reset() { m_now = m_start; return &m_now->m_value; };
	T* next()
	{
		if (m_now != NULL) m_now = m_now->m_next;
		return &m_now->m_value;
	}
	T& operator[] (uint32_t index)
	{
		Node<T>* ptr = m_start;
		if (index < length)
		{
			for (uint32_t a = 0; a < index; a++)
			{
				if (ptr->m_next != NULL) ptr = ptr->m_next;
				else break;
			}
		}
		return ptr->m_value;
	}
};

#endif
