#ifndef _HASHTABLE_H
#define _HASHTABLE_H

#include "board.h"


#include <optional>



template <typename KeyType, typename ValueType, size_t TableSize>
class HashTable {
	
private:
    struct Entry 
	{
        KeyType key;
        ValueType value;
        bool deleted = false;
		bool has_value = false;
    };
	


   
    size_t hash(const KeyType& key) const 
	{
        return std::hash<KeyType>{}(key) % TableSize;
    }

    Entry table[TableSize];
    size_t item_count;
public:
    HashTable() : item_count(0) 
	{
        for (size_t i = 0; i < TableSize; ++i) {
            
			table[i].has_value = false;
        }
    }

    bool insert(const KeyType& key, const ValueType& value) 
	{
        size_t index = hash(key);

        for (size_t i = 0; i < TableSize; ++i) {
            size_t probe_index = (index + i) % TableSize;

            
            if (!table[probe_index].has_value || table[probe_index].deleted) {
                //table[probe_index] = {key, value, false, true};
				table[probe_index].key = key;
				table[probe_index].value = value;
				table[probe_index].deleted = false;
				table[probe_index].has_value = true;
                ++item_count;
                return true;
            } else if (table[probe_index].key == key && !table[probe_index].deleted) {
                
                table[probe_index].value = value;
                return true;
            }
        }
        return false;  
    }

   
    ValueType find(const KeyType& key) const
	{
        size_t index = hash(key);

        for (size_t i = 0; i < TableSize; ++i) {
            size_t probe_index = (index + i) % TableSize;

            if (table[probe_index].key == key && !table[probe_index].deleted) {
                return table[probe_index].value;
            }
        }
        return NULL;
    }

    
    bool remove(const KeyType& key) 
	{
        size_t index = hash(key);

        for (size_t i = 0; i < TableSize; ++i) {
            size_t probe_index = (index + i) % TableSize;

            if (!table[probe_index].has_value) {
                return false;  
            } else if (table[probe_index].key == key && !table[probe_index].deleted) {
                table[probe_index].deleted = true;
				table[probe_index].has_value = false;
                --item_count;
                return true;
            }
        }
        return false;
    }


};


#endif
