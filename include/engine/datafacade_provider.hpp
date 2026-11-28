#ifndef OSRM_ENGINE_DATAFACADE_PROVIDER_HPP
#define OSRM_ENGINE_DATAFACADE_PROVIDER_HPP

#include "engine/datafacade.hpp"
#include "engine/datafacade/contiguous_internalmem_datafacade.hpp"
#include "engine/datafacade/mmap_memory_allocator.hpp"
#include "engine/datafacade_factory.hpp"

namespace osrm::engine
{
namespace detail
{

template <typename AlgorithmT, template <typename A> class FacadeT>
class ExternalProvider final
{
  public:
    using Facade = FacadeT<AlgorithmT>;

    explicit ExternalProvider(const storage::StorageConfig &config)
        : facade_factory(std::make_shared<datafacade::MMapMemoryAllocator>(config))
    {
    }

    std::shared_ptr<const Facade> Get(const api::BaseParameters &params) const
    { return facade_factory.Get(params); }

  private:
    DataFacadeFactory<FacadeT, AlgorithmT> facade_factory;
};

} // namespace detail

template <typename AlgorithmT>
using ExternalProvider = detail::ExternalProvider<AlgorithmT, DataFacade>;
} // namespace osrm::engine

#endif
